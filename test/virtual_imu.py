# SPDX-License-Identifier: Apache-2.0
"""A virtual Pico + LSM6DS3: a uinput device with the firmware's axes, name and report rate.

    python3 test/virtual_imu.py /tmp/virtual_imu [--fuzz]

The argument is a symlink to create to the event node: give it to the driver as `device`. The IMU
lies still, z up, with a gyro bias. Commands on stdin, one per line:

    gap       lose 3 reports
    flags N   send the next report with these flags
    restart   the Pico restarts: the timestamp and the sequence start again
    burst N   send N reports at once (enough of them overflow the driver's queue)
    silence   stop sending; `resume` continues
    unplug    remove the device; `plug` brings it back

Needs write access to /dev/uinput. In a container without the host's /dev/input it makes the event
node itself (docker run -u 0 --device /dev/uinput --device-cgroup-rule 'c 13:* rmw').
"""

import argparse
import fcntl
import glob
import os
import random
import select
import struct
import sys
import time

from pico_lsm6ds3_ros2.report import (ABS_MISC, ABS_RUDDER, ABS_THROTTLE, ABS_WHEEL, ALL_CODES,
                                      CODE_ACCEL, CODE_GYRO, EV_ABS, EV_SYN, SYN_REPORT, WRAP)

PERIOD = 4756e-6
BIAS = dict(zip(CODE_GYRO, (680, -3900, 80)))       # about (0.026, -0.149, 0.003) rad/s
GRAVITY = dict(zip(CODE_ACCEL, (0, 0, 65574)))

# linux/uinput.h
UI_DEV_CREATE = 0x5501
UI_DEV_DESTROY = 0x5502
UI_DEV_SETUP = 0x405c5503
UI_ABS_SETUP = 0x401c5504
UI_SET_EVBIT = 0x40045564
UI_SET_ABSBIT = 0x40045567
UI_GET_SYSNAME_64 = 0x8040552c


class VirtualImu:

    def __init__(self, link, fuzz=False):
        self.link = link
        self.fuzz = fuzz
        self.fd = None
        self.rng = random.Random(1)
        self.values = {}
        self.start = time.monotonic()
        self.sequence = 0
        self.flags = 0

    def plug(self):
        self.fd = os.open('/dev/uinput', os.O_WRONLY | os.O_NONBLOCK)
        fcntl.ioctl(self.fd, UI_SET_EVBIT, EV_ABS)
        for code in ALL_CODES:
            fcntl.ioctl(self.fd, UI_SET_ABSBIT, code)
            low = 0 if code in (ABS_MISC, ABS_RUDDER, ABS_WHEEL) else -2**31 + 1
            fuzz = 16 if self.fuzz and code in CODE_GYRO else 0
            fcntl.ioctl(self.fd, UI_ABS_SETUP,
                        struct.pack('=H2x6i', code, 0, low, 2**31 - 1, fuzz, 0, 0))
        fcntl.ioctl(self.fd, UI_DEV_SETUP,
                    struct.pack('=4H80sI', 0x03, 0x2e8a, 0x000a, 1, b'LSM6DS3', 0))
        fcntl.ioctl(self.fd, UI_DEV_CREATE)
        name = fcntl.ioctl(self.fd, UI_GET_SYSNAME_64, bytes(64)).split(b'\0')[0].decode()
        event = glob.glob(f'/sys/devices/virtual/input/{name}/event*')[0]
        node = '/dev/input/' + os.path.basename(event)
        deadline = time.monotonic() + 2.0
        while not os.access(node, os.R_OK) and time.monotonic() < deadline:
            if os.geteuid() == 0 and not os.path.exists('/run/udev'):
                with open(event + '/dev') as f:
                    major, minor = map(int, f.read().split(':'))
                os.makedirs('/dev/input', exist_ok=True)
                os.mknod(node, 0o020666, os.makedev(major, minor))
            time.sleep(0.05)
        self.node = node
        self.values = {}
        temporary = self.link + '.new'
        os.symlink(node, temporary)
        os.replace(temporary, self.link)

    def unplug(self):
        os.unlink(self.link)
        fcntl.ioctl(self.fd, UI_DEV_DESTROY)
        os.close(self.fd)
        self.fd = None
        if not os.path.exists('/run/udev') and os.path.exists(self.node):
            os.unlink(self.node)

    def restart(self):
        self.start = time.monotonic()
        self.sequence = 0

    def send(self):
        """One report. The input core drops the values that did not change."""
        self.sequence += 1
        values = {c: b + round(self.rng.gauss(0, 70)) for c, b in BIAS.items()}
        values.update({c: g + round(self.rng.gauss(0, 80)) for c, g in GRAVITY.items()})
        values[ABS_MISC] = round((time.monotonic() - self.start) * 1e6) % WRAP
        values[ABS_RUDDER] = self.sequence % WRAP
        values[ABS_THROTTLE] = -80
        values[ABS_WHEEL], self.flags = self.flags, 0
        events = [(EV_ABS, c, v) for c, v in values.items()] + [(EV_SYN, SYN_REPORT, 0)]
        os.write(self.fd, b''.join(struct.pack('=qqHHi', 0, 0, *e) for e in events))

    def run(self, commands):
        self.plug()
        print(f'{self.link} -> {self.node}', flush=True)
        silent = False
        due = time.monotonic()
        while True:
            due = max(due + PERIOD, time.monotonic() - 0.1)
            if select.select([commands], [], [], max(0.0, due - time.monotonic()))[0]:
                line = commands.readline().decode()
                if not line:
                    break
                command, *args = line.split()
                if command == 'gap':
                    self.sequence += 3
                elif command == 'flags':
                    self.flags = int(args[0])
                elif command == 'restart':
                    self.restart()
                elif command == 'burst':
                    for _ in range(int(args[0])):
                        self.send()
                elif command in ('silence', 'resume'):
                    silent = command == 'silence'
                elif command in ('plug', 'unplug'):
                    getattr(self, command)()
                else:
                    raise ValueError(line)
                time.sleep(max(0.0, due - time.monotonic()))
            if self.fd is not None and not silent:
                self.send()
        if self.fd is not None:
            self.unplug()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('link')
    parser.add_argument('--fuzz', action='store_true', help='give the gyro axes fuzz')
    options = parser.parse_args()
    # Unbuffered, so select() sees every line.
    VirtualImu(options.link, options.fuzz).run(os.fdopen(sys.stdin.fileno(), 'rb', 0))
