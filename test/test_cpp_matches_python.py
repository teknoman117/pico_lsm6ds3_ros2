# SPDX-License-Identifier: Apache-2.0
"""Feeds one synthetic event stream to both drivers' code and compares what they publish.

The Python side runs ImuDriver's own _stream() on a fake device, without a node; the C++ side is
test/replay.cpp. The stream has clock drift, arrival jitter, the timestamp wrap, motion, a
sequence gap, a kernel buffer overflow (SYN_DROPPED), firmware flags, a Pico restart, host clock
steps and a reconnection.
"""

import errno
import os
import random
import subprocess
from collections import deque
from types import SimpleNamespace

import pytest

from pico_lsm6ds3_ros2 import driver_node
from pico_lsm6ds3_ros2.driver_node import ImuDriver
from pico_lsm6ds3_ros2.report import (ABS_MISC, ABS_RUDDER, ABS_THROTTLE, ABS_WHEEL, ALL_CODES,
                                      EV_ABS, EV_SYN, FLAG_ERROR, FLAG_SAMPLE_MISSED,
                                      FLAG_USB_BUSY, SYN_DROPPED, SYN_REPORT, WRAP, Scaler,
                                      SequenceTracker)
from pico_lsm6ds3_ros2.stationary import (GyroBiasEstimator, ImuStationaryDetector,
                                          OdomStationaryDetector)
from pico_lsm6ds3_ros2.timesync import TimestampMapper

PERIOD_US = 4756
HOST_START = 1.8e9
DRIFT = -60e-6
SECONDS = 130
BIAS_COUNTS = (680, -3900, 80)      # sums of 8, about (0.026, -0.149, 0.003) rad/s


real_time = driver_node.to_time_msg


def moving(t):
    return 1.0 < t < 1.5 or 40 < t < 48 or 100 < t < 101


def synthetic_stream():
    """Returns the commands of replay.cpp, as tuples."""
    rng = random.Random(7)
    commands = []
    values = {c: 0 for c in ALL_CODES}
    raw = WRAP - 15_000_000         # the timestamp wraps after 15 s
    sequence = 1000
    host_step = 0.0
    done = set()

    def once(name, when):
        if t >= when and name not in done:
            done.add(name)
            return True
        return False

    def device_values():
        return [values[c] for c in ALL_CODES]

    def events(changed, host):
        sec, usec = divmod(round(host * 1e6), 1_000_000)
        for code, value in changed:
            commands.append(('ev', t, sec, usec, EV_ABS, code, value))
        return sec, usec

    t = 0.0                         # true time, s; also the steady clock
    commands.append(('open', t, *device_values()))
    next_odom = 0.0
    while t < SECONDS:
        t += PERIOD_US * 1e-6
        raw += PERIOD_US
        sequence += 1
        if once('gap', 20):
            t += 3 * PERIOD_US * 1e-6
            raw += 3 * PERIOD_US
            sequence += 3
        if once('restart', 55):     # the Pico restarts: 0.6 s of silence, and it counts from 0
            t += 0.6
            raw, sequence = 300_000, 0
        if once('step forward', 70):
            host_step += 2.0
        if once('step back', 80):
            host_step -= 0.25
        if once('reconnect', 90):
            t += 3.0
            raw += 3_000_000
            commands.append(('open', t, *device_values()))

        true_host = HOST_START + host_step + t
        if t >= next_odom:
            next_odom = t + 0.02
            v = 0.2 if moving(t) else 0.0
            commands.append(('odom', true_host, v, 0.0, v))

        sigma, turn = (8000, 20_000) if moving(t) else (70, 0)
        new = {c: round(rng.gauss(b + turn, sigma))
               for c, b in zip(ALL_CODES[:3], BIAS_COUNTS)}
        for c, g in zip(ALL_CODES[3:6], (0, 0, 65574)):
            new[c] = round(rng.gauss(g, 80 + sigma / 10))
        # Clock drift: a negative DRIFT is a Pico clock that runs fast.
        new[ABS_MISC] = round(raw - DRIFT * t * 1e6) % WRAP
        new[ABS_RUDDER] = sequence % WRAP
        new[ABS_THROTTLE] = round(-80 + t / 10)
        flags = FLAG_SAMPLE_MISSED if rng.random() < 0.001 else 0
        flags |= FLAG_USB_BUSY if rng.random() < 0.001 else 0
        if 35 < t < 35.1:
            flags = FLAG_ERROR
            new.update({c: 0 for c in ALL_CODES[:6]})
        new[ABS_WHEEL] = flags

        # The input core sends only what changed.
        changed = [(c, v) for c, v in new.items() if values[c] != v]
        values.update(new)
        latency = 2e-4 + rng.random() * 1.5e-3 + (0.03 if rng.random() < 0.002 else 0.0)
        host = true_host + latency
        sec, usec = events(changed[2:] if 30 < t < 30.005 else changed, host)
        if once('overflow', 30):
            commands.insert(len(commands) - len(changed) + 3,
                            ('ev', t, sec, usec, EV_SYN, SYN_DROPPED, 0))
            commands.append(('state', *device_values()))
        commands.append(('ev', t, sec, usec, EV_SYN, SYN_REPORT, 0))
    assert done == {'gap', 'restart', 'step forward', 'step back', 'reconnect', 'overflow'}
    return commands


class FakeDevice:
    """An evdev.InputDevice that replays the commands up to the next 'open'."""

    name = 'LSM6DS3'
    uniq = 'TEST'
    path = '/dev/input/fake'

    def __init__(self, commands, driver, clock):
        self.commands, self.driver, self.clock = commands, driver, clock
        self.fd, self.writer = os.pipe()
        os.write(self.writer, b'x')          # always readable
        _, self.clock.now, *values = commands.popleft()
        self.values = dict(zip(ALL_CODES, values))

    def capabilities(self):
        return {EV_ABS: [(c, SimpleNamespace(fuzz=0, flat=0)) for c in ALL_CODES]}

    def absinfo(self, code):
        return SimpleNamespace(value=self.values[code])

    def read(self):
        while self.commands and self.commands[0][0] != 'open':
            command = self.commands.popleft()
            if command[0] == 'odom':
                self.driver.odom_still.update(*command[1:])
            elif command[0] == 'state':
                self.values = dict(zip(ALL_CODES, command[1:]))
            else:
                _, self.clock.now, sec, usec, etype, code, value = command
                yield SimpleNamespace(type=etype, code=code, value=value, sec=sec, usec=usec)
        os.close(self.fd)
        os.close(self.writer)
        raise OSError(errno.ENODEV, 'end of the stream')


class Silent:
    """Stands in for the logger, the updater and the stop event."""

    def __getattr__(self, name):
        return lambda *args, **kwargs: False


def run_python(commands, source, monkeypatch):
    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(driver_node, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    stamps = []
    monkeypatch.setattr(driver_node, 'to_time_msg', lambda s: stamps.append(s) or real_time(s))
    out = []

    def publish(msg):
        w, a = msg.angular_velocity, msg.linear_acceleration
        out.append((stamps[-1], w.x, w.y, w.z, a.x, a.y, a.z))

    d = SimpleNamespace(
        frame_id='imu_link', temp_sens_param=0.0, zero_fuzz=True, bias_init_timeout=10.0,
        stationary_source=source, gyro_var=[0.0] * 3, accel_var=[0.0] * 3,
        scaler=Scaler(), timesync=TimestampMapper(), sequence=SequenceTracker(),
        imu_still=ImuStationaryDetector(), odom_still=OdomStationaryDetector(),
        bias=GyroBiasEstimator(), imu_pub=SimpleNamespace(publish=publish), temp_pub=None,
        reports=0, published=0, stationary=False, stop=Silent(), updater=Silent(),
        flag_counts={FLAG_SAMPLE_MISSED: 0, FLAG_USB_BUSY: 0, FLAG_ERROR: 0},
        get_logger=Silent)
    for method in ('_check_axes', '_initial_values', '_handle', '_restart_bias'):
        setattr(d, method, getattr(ImuDriver, method).__get__(d))
    commands = deque(commands)
    while commands:
        with pytest.raises(OSError, match='end of the stream'):
            ImuDriver._stream(d, FakeDevice(commands, d, clock), FakeDevice.path)
    fc = d.flag_counts
    return out, [d.reports, d.published, d.sequence.lost, d.sequence.gaps, fc[FLAG_SAMPLE_MISSED],
                 fc[FLAG_USB_BUSY], fc[FLAG_ERROR], d.timesync.resets, int(d.bias.initialized),
                 int(d.stationary), d.timesync.drift_ppm, d.timesync.latency, *d.bias.bias]


def run_cpp(commands, source):
    text = f'source {source}\n' + '\n'.join(' '.join(map(repr_plain, c)) for c in commands)
    result = subprocess.run([os.environ['REPLAY']], input=text, capture_output=True, text=True,
                            check=True)
    lines = [line.split() for line in result.stdout.splitlines()]
    return ([tuple(map(float, x[1:])) for x in lines if x[0] == 'imu'],
            [float(x) for x in lines[-1][1:]])


def repr_plain(x):
    return x if isinstance(x, str) else repr(x)


@pytest.mark.parametrize('source', ['imu', 'odom', 'both'])
def test_same_output(source, monkeypatch):
    commands = synthetic_stream()
    python, python_status = run_python(commands, source, monkeypatch)
    cpp, cpp_status = run_cpp(commands, source)

    # The stream did what it is for.
    reports, published, lost, gaps, missed, busy, errors, resets, initialized = python_status[:9]
    assert reports > 25_000 and published > 20_000 and initialized
    assert lost > 3 and gaps >= 2 and missed and busy and errors and resets == 3

    assert cpp_status[:10] == python_status[:10]
    assert len(cpp) == len(python)
    worst = [max(abs(a[i] - b[i]) for a, b in zip(python, cpp)) for i in range(7)]
    print(f'{source}: {len(cpp)} messages; largest difference: stamp {worst[0]:.3g} s, '
          f'gyro {max(worst[1:4]):.3g} rad/s, accel {max(worst[4:]):.3g} m/s^2')
    # Python's sum() is compensated, so the drift fit differs in the last bits. A double holds the
    # stamp, seconds since 1970, to 0.24 us.
    assert worst[0] <= 0.5e-6
    assert max(worst[1:]) < 1e-9
    assert cpp_status[10:] == pytest.approx(python_status[10:], rel=1e-6, abs=1e-9)
