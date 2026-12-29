# 7. Event device

**Owns:** `src/evdev_device.hpp`, `src/evdev_device.cpp`. **Needs:** nothing, not even ROS. Linux only.

The kernel's evdev interface, and a stop signal that can interrupt a wait for it.

## Interface

```cpp
// SPDX-License-Identifier: Apache-2.0
// The kernel's evdev interface (linux/input.h), without libevdev. No ROS here.
#ifndef EVDEV_DEVICE_HPP_
#define EVDEV_DEVICE_HPP_

#include <linux/input.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace pico_lsm6ds3_ros2
{

/// A failed operation on the device. what() reads "[Errno 13] Permission denied: '/dev/...'", as
/// the Python driver logs it.
class DeviceError : public std::runtime_error
{
public:
  DeviceError(int error, const std::string & path);
  /// text instead of the system's message.
  DeviceError(int error, const std::string & text, const std::string & path);

  int error() const { return error_; }

private:
  int error_;
};

/// Owns a file descriptor.
class FileDescriptor
{
public:
  explicit FileDescriptor(int fd = -1) : fd_(fd) {}
  ~FileDescriptor();
  FileDescriptor(const FileDescriptor &) = delete;
  FileDescriptor & operator=(const FileDescriptor &) = delete;

  int get() const { return fd_; }

private:
  int fd_;
};

/// A stop request that wakes a thread blocked in poll() (an eventfd). Once set, it stays set.
class StopEvent
{
public:
  StopEvent();

  void set();
  int fd() const { return fd_.get(); }

  /// Sleeps for the duration, or until set. Returns whether it is set.
  bool wait_for(std::chrono::milliseconds duration) const;

private:
  FileDescriptor fd_;
};

/// The first path matching the glob pattern, in byte order; empty if there is none.
std::string first_match(const std::string & pattern);

/// An open event node. Every method that talks to the device throws DeviceError on failure.
///
/// The events carry the kernel's timestamps, taken when the USB transfer completed. Their clock is
/// CLOCK_REALTIME, evdev's default and the clock of ROS time: do not change it (EVIOCSCLOCKID).
class EvdevDevice
{
public:
  /// Opens read-write if allowed (set_absinfo() needs it), else read-only. Never blocks.
  explicit EvdevDevice(const std::string & path);

  const std::string & path() const { return path_; }
  const std::string & name() const { return name_; }
  const std::string & uniq() const { return uniq_; }  // the serial number; may be empty

  bool has_axis(std::uint16_t code) const;
  input_absinfo absinfo(std::uint16_t code) const;
  void set_absinfo(std::uint16_t code, const input_absinfo & info);

  /// Blocks, without a timeout, until there are events (true) or stop is set (false). When the
  /// device is removed, the kernel hangs up the descriptor: that also wakes this up, and it throws
  /// ENODEV. So there is nothing to poll for.
  bool wait(const StopEvent & stop) const;

  /// Reads the pending events, at most events.size(). Returns how many; 0 if there are none.
  std::size_t read(std::vector<input_event> & events) const;

private:
  std::string path_;
  FileDescriptor fd_;
  std::string name_;
  std::string uniq_;
  std::vector<std::uint8_t> axes_;  // bit field of ABS codes
};

}  // namespace pico_lsm6ds3_ros2

#endif  // EVDEV_DEVICE_HPP_
```

## `DeviceError`

The text is `[Errno <number>] <message>: '<path>'`, and without the last part if the path is empty.
*Why:* that is how Python prints an `OSError`, and both drivers log the same. The message is the
system's (`std::generic_category().message()`; `strerror()` is not thread-safe), or the given text.

## `StopEvent`

An `eventfd`, non-blocking and close-on-exec. `set()` writes 1, can be called from any thread, and
cannot be undone. `wait_for()` polls it with the time that is left on the steady clock, rounded up to
milliseconds, and goes on after `EINTR`. A failed `eventfd()` throws `std::system_error`.

## `first_match`

`glob()` without its sorting, then the smallest match by bytes. *Why:* `glob()` sorts by the locale,
Python's `sorted()` does not. Always `globfree()`.

## `EvdevDevice`

- **Constructor:** opens with `O_RDWR | O_NONBLOCK | O_CLOEXEC`, and if that fails with `O_RDONLY`
  instead. Writing is only needed for `set_absinfo()`. Then `EVIOCGNAME`, `EVIOCGUNIQ` (a failure
  means that there is none), and `EVIOCGBIT(EV_ABS)` for the axes. Everything else that fails throws
  with the path.
- **It must not** call `EVIOCSCLOCKID`. The events' times are then on `CLOCK_REALTIME`, like ROS time.
- **It must not** grab the device.
- `absinfo()`, `set_absinfo()`: `EVIOCGABS`, `EVIOCSABS`.
- `wait(stop)`: `poll()` on both descriptors, without a timeout.
  - The stop comes first: if it is set, return `false`, whatever the device says.
  - `POLLHUP`, `POLLERR` or `POLLNVAL` of the device: throw `ENODEV`. The kernel hangs up when the
    device is removed, also if it was silent before. That is why nothing has to be polled.
  - Go on after `EINTR`.
- `read(events)`: one `read()` of at most the vector's size. `EAGAIN` and `EINTR` give 0. The kernel
  only returns whole events.
- Errors of the methods have an empty path.

`FileDescriptor` closes what it owns, and cannot be copied or moved.

## Acceptance

`test_virtual_device` passes ([chapter 11](11-tests.md)); it covers opening, fuzz, a full queue,
unplugging while silent, and stopping. `test_imu_driver` covers stopping while there is no device.
