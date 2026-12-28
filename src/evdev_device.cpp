// SPDX-License-Identifier: Apache-2.0
#include "evdev_device.hpp"

#include <fcntl.h>
#include <glob.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <climits>
#include <system_error>

namespace pico_lsm6ds3_ros2
{

namespace
{
int open_event_node(const std::string & path)
{
  const int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
  return fd >= 0 ? fd : ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
}

std::string error_text(int error)
{
  return std::generic_category().message(error);  // thread-safe, unlike strerror()
}
}  // namespace

DeviceError::DeviceError(int error, const std::string & path)
: DeviceError(error, error_text(error), path)
{
}

DeviceError::DeviceError(int error, const std::string & text, const std::string & path)
: std::runtime_error(
    "[Errno " + std::to_string(error) + "] " + text + (path.empty() ? "" : ": '" + path + "'")),
  error_(error)
{
}

FileDescriptor::~FileDescriptor()
{
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

StopEvent::StopEvent() : fd_(::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC))
{
  if (fd_.get() < 0) {
    throw std::system_error(errno, std::generic_category(), "eventfd");
  }
}

void StopEvent::set()
{
  const std::uint64_t one = 1;
  // It can only fail when the counter is full, and then the event is set anyway.
  [[maybe_unused]] const auto written = ::write(fd_.get(), &one, sizeof(one));
}

bool StopEvent::wait_for(std::chrono::milliseconds duration) const
{
  using Clock = std::chrono::steady_clock;
  const auto end = Clock::now() + duration;
  pollfd fd{fd_.get(), POLLIN, 0};
  while (true) {
    const auto left = std::chrono::ceil<std::chrono::milliseconds>(end - Clock::now()).count();
    const int n = ::poll(&fd, 1, static_cast<int>(std::clamp<std::int64_t>(left, 0, INT_MAX)));
    if (n > 0) {
      return true;
    }
    if (n == 0 && Clock::now() >= end) {
      return false;
    }  // else interrupted by a signal, or woken early
  }
}

std::string first_match(const std::string & pattern)
{
  glob_t found{};
  std::string first;
  if (::glob(pattern.c_str(), GLOB_NOSORT, nullptr, &found) == 0) {
    // glob() itself would sort by the locale.
    first = *std::min_element(
      found.gl_pathv, found.gl_pathv + found.gl_pathc,
      [](const char * a, const char * b) { return std::string(a) < b; });
  }
  ::globfree(&found);
  return first;
}

EvdevDevice::EvdevDevice(const std::string & path)
: path_(path), fd_(open_event_node(path)), axes_(ABS_CNT / 8 + 1)
{
  if (fd_.get() < 0) {
    throw DeviceError(errno, path_);
  }
  char text[256] = {};
  if (::ioctl(fd_.get(), EVIOCGNAME(sizeof(text) - 1), text) < 0) {
    throw DeviceError(errno, path_);  // not an event node
  }
  name_ = text;
  std::fill(std::begin(text), std::end(text), '\0');
  if (::ioctl(fd_.get(), EVIOCGUNIQ(sizeof(text) - 1), text) >= 0) {  // fails if there is none
    uniq_ = text;
  }
  if (::ioctl(fd_.get(), EVIOCGBIT(EV_ABS, axes_.size()), axes_.data()) < 0) {
    throw DeviceError(errno, path_);
  }
}

bool EvdevDevice::has_axis(std::uint16_t code) const
{
  return code < ABS_CNT && (axes_[code / 8] >> (code % 8) & 1) != 0;
}

input_absinfo EvdevDevice::absinfo(std::uint16_t code) const
{
  input_absinfo info{};
  if (::ioctl(fd_.get(), EVIOCGABS(code), &info) < 0) {
    throw DeviceError(errno, "");
  }
  return info;
}

void EvdevDevice::set_absinfo(std::uint16_t code, const input_absinfo & info)
{
  if (::ioctl(fd_.get(), EVIOCSABS(code), &info) < 0) {
    throw DeviceError(errno, "");
  }
}

bool EvdevDevice::wait(const StopEvent & stop) const
{
  pollfd fds[2] = {{stop.fd(), POLLIN, 0}, {fd_.get(), POLLIN, 0}};
  while (::poll(fds, 2, -1) < 0) {
    if (errno != EINTR) {
      throw DeviceError(errno, "");
    }
  }
  if (fds[0].revents != 0) {
    return false;
  }
  if ((fds[1].revents & (POLLHUP | POLLERR | POLLNVAL)) != 0) {
    throw DeviceError(ENODEV, "");
  }
  return true;
}

std::size_t EvdevDevice::read(std::vector<input_event> & events) const
{
  const ssize_t bytes = ::read(fd_.get(), events.data(), events.size() * sizeof(input_event));
  if (bytes < 0) {
    if (errno == EAGAIN || errno == EINTR) {
      return 0;
    }
    throw DeviceError(errno, "");
  }
  return static_cast<std::size_t>(bytes) / sizeof(input_event);
}

}  // namespace pico_lsm6ds3_ros2
