# SPDX-License-Identifier: Apache-2.0
"""Both drivers, end to end, on a virtual device (virtual_imu.py): a gap, firmware flags, a Pico
restart, a full kernel buffer, a silent device, unplugging. They must publish and log the same.

Skipped unless PICO_LSM6DS3_UINPUT=1, because it adds an input device to the machine while it runs.
"""

import math
import os
import re
import signal
import subprocess
import sys
import time

import pytest

pytestmark = pytest.mark.skipif(os.environ.get('PICO_LSM6DS3_UINPUT') != '1',
                                reason='set PICO_LSM6DS3_UINPUT=1 to run it')

HERE = os.path.dirname(os.path.abspath(__file__))


class Listener:
    """Collects what a driver publishes."""

    def __init__(self):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from sensor_msgs.msg import Imu, Temperature
        self.rclpy = rclpy
        self.node = rclpy.create_node('test_listener')
        self.imu, self.temperature, self.diagnostics = [], [], []
        self.node.create_subscription(Imu, 'imu/data_raw', self.imu.append, 50)
        self.node.create_subscription(Temperature, 'imu/temperature', self.temperature.append, 10)
        self.node.create_subscription(DiagnosticArray, '/diagnostics', self.diagnostics.append, 10)

    def wait(self, condition, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def spin(self, seconds):
        self.wait(lambda: False, seconds)

    def status(self):
        return self.diagnostics[-1].status[0]


@pytest.fixture
def listener():
    import rclpy
    rclpy.init()
    listener = Listener()
    yield listener
    listener.node.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def imu(tmp_path):
    link = str(tmp_path / 'imu')
    process = subprocess.Popen(
        [sys.executable, os.path.join(HERE, 'virtual_imu.py'), link, '--fuzz'],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
        env={**os.environ, 'PYTHONPATH': os.path.dirname(HERE) + ':' + os.environ['PYTHONPATH']})
    assert process.stdout.readline().startswith(link)

    def command(text):
        process.stdin.write(text + '\n')
        process.stdin.flush()
    command.link = link
    yield command
    process.stdin.close()
    process.wait(5)


def normalize(log):
    """The messages, without what differs between runs."""
    out = []
    for line in log.splitlines():
        m = re.match(r'\[(INFO|WARN|ERROR)\] \[[\d.]+\] \[pico_lsm6ds3_driver\]: (.*)', line)
        if m:
            text = re.sub(r'-?\d+\.\d+(e-\d+)?', 'N', m[2])
            # The Python driver also looks for the path itself, and can be first to notice.
            text = text.replace('device node removed', 'No such device')
            text = re.sub(r'\d+ report\(s\) lost \(sequence gap\); \d+', 'N lost; N', text)
            out.append((m[1], re.sub(r'event\d+|/\S*/imu\b', 'DEVICE', text)))
    return out


logs = {}


@pytest.mark.parametrize('executable', ['driver', 'driver_node'])
def test_driver(executable, imu, listener):
    driver = subprocess.Popen(
        ['ros2', 'run', 'pico_lsm6ds3_ros2', executable, '--ros-args',
         '-p', f'device:={imu.link}', '-p', 'reconnect_interval:=0.5'],
        stderr=subprocess.PIPE, text=True, start_new_session=True)
    try:
        assert listener.wait(lambda: len(listener.imu) > 200, 20)
        listener.imu.clear()
        listener.spin(3)
        messages = list(listener.imu)
        stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in messages]
        assert (len(stamps) - 1) / (stamps[-1] - stamps[0]) == pytest.approx(210.3, abs=2)
        assert all(b > a for a, b in zip(stamps, stamps[1:]))
        m = messages[0]
        assert m.header.frame_id == 'imu_link' and m.orientation_covariance[0] == -1.0
        assert list(m.angular_velocity_covariance)[::4] == [3.2e-06, 1.0e-05, 2.7e-06]
        for axis, gravity in (('x', 0.0), ('y', 0.0), ('z', 9.81)):
            rates = [getattr(m.angular_velocity, axis) for m in messages]
            accels = [getattr(m.linear_acceleration, axis) for m in messages]
            assert abs(math.fsum(rates) / len(rates)) < 1e-3        # the bias is gone
            assert math.fsum(accels) / len(accels) == pytest.approx(gravity, abs=0.02)
        assert listener.temperature[-1].temperature == 20.0

        status = listener.status()
        values = {v.key: v.value for v in status.values}
        assert (status.level, status.message) == (b'\x00', 'ok')
        assert status.name == 'pico_lsm6ds3_driver: IMU'
        assert status.hardware_id == f'LSM6DS3  {imu.link}'
        assert values['device'] == f'{imu.link} (LSM6DS3)'
        assert values['fuzz/flat found'] == '{3: (16, 0), 4: (16, 0), 5: (16, 0)}'
        assert values['gyro bias estimated'] == values['stationary'] == 'True'
        logs[executable + ' keys'] = [v.key for v in status.values]

        def expect(command, level, message, timeout=4.0):
            listener.diagnostics.clear()
            imu(command)
            assert listener.wait(
                lambda: listener.diagnostics and listener.status().level == level and
                re.search(message, listener.status().message), timeout), command

        expect('gap', b'\x01', 'lost 3 reports, 0 missed samples, 0 USB busy')
        expect('flags 3', b'\x01', 'lost 0 reports, 1 missed samples, 1 USB busy')
        expect('flags 4', b'\x02', 'firmware reports a sensor error')
        # The bias changes at every power-up, so it is measured again.
        expect('restart', b'\x01', 'estimating the gyro bias')
        expect('resume', b'\x00', 'ok', 8.0)
        # SYN_DROPPED. A driver that runs can be fast enough to empty the queue meanwhile.
        os.killpg(driver.pid, signal.SIGSTOP)
        imu('burst 200')
        time.sleep(0.5)
        os.killpg(driver.pid, signal.SIGCONT)
        expect('resume', b'\x01', r'lost \d+ reports')
        expect('silence', b'\x02', 'no reports')
        # Unplugged while silent: only the kernel's hang-up tells.
        expect('unplug', b'\x02', 'device not connected', 2.5)
        listener.imu.clear()
        expect('plug\nresume', b'\x00', 'ok', 8.0)
        assert listener.wait(lambda: listener.imu, 2)
        assert {v.key: v.value for v in listener.status().values}['time sync restarts'] == '1'
    finally:
        start = time.monotonic()
        os.killpg(driver.pid, signal.SIGINT)
        log = driver.communicate(timeout=10)[1]
        print(log)
        print(f'{executable}: stopped after {time.monotonic() - start:.2f} s')
    logs[executable] = normalize(log)


def test_same_logs_and_diagnostics():
    assert logs['driver keys'] == logs['driver_node keys']
    assert logs['driver'] == logs['driver_node']
