#include "r550_serial/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace r550_serial
{
namespace
{

constexpr std::chrono::milliseconds write_timeout{50};

[[noreturn]] void throw_errno(int error, const std::string & what)
{
  throw std::system_error(error, std::generic_category(), what);
}

speed_t baud_constant(unsigned baud)
{
  switch (baud) {
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    default:
      throw std::invalid_argument("unsupported baud rate " + std::to_string(baud));
  }
}

bool configure(int fd, speed_t speed)
{
  // flock instead of TIOCEXCL: the latter stays set after a killed process while another one, such
  // as the emulator, keeps the pty open.
  if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
    return false;
  }
  termios settings{};
  if (::tcgetattr(fd, &settings) != 0) {
    return false;
  }
  ::cfmakeraw(&settings);
  settings.c_cflag |= CLOCAL | CREAD;
  // Without HUPCL, closing the port leaves DTR alone, which can reset the controller.
  settings.c_cflag &= ~static_cast<tcflag_t>(HUPCL);
  settings.c_cc[VMIN] = 1;
  settings.c_cc[VTIME] = 0;
  return ::cfsetispeed(&settings, speed) == 0 && ::cfsetospeed(&settings, speed) == 0 &&
         ::tcsetattr(fd, TCSANOW, &settings) == 0 && ::tcflush(fd, TCIOFLUSH) == 0;
}

}  // namespace

SerialPort::SerialPort(const std::string & path, unsigned baud)
{
  const speed_t speed = baud_constant(baud);
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    throw_errno(errno, "cannot open " + path);
  }
  if (!configure(fd_, speed)) {
    const int error = errno;
    ::close(fd_);
    throw_errno(error, "cannot configure " + path);
  }
}

SerialPort::~SerialPort()
{
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

SerialPort::SerialPort(SerialPort && other) noexcept : fd_(std::exchange(other.fd_, -1)) {}

SerialPort & SerialPort::operator=(SerialPort && other) noexcept
{
  // The old descriptor is closed by `other`.
  std::swap(fd_, other.fd_);
  return *this;
}

std::size_t SerialPort::read(std::span<std::uint8_t> buffer)
{
  while (true) {
    const ssize_t count = ::read(fd_, buffer.data(), buffer.size());
    if (count > 0) {
      return static_cast<std::size_t>(count);
    }
    if (count == 0) {
      throw_errno(EIO, "serial port hung up");
    }
    if (errno == EAGAIN) {
      return 0;
    }
    if (errno != EINTR) {
      throw_errno(errno, "serial read failed");
    }
  }
}

void SerialPort::write(std::span<const std::uint8_t> data)
{
  const auto deadline = std::chrono::steady_clock::now() + write_timeout;
  while (!data.empty()) {
    const ssize_t count = ::write(fd_, data.data(), data.size());
    if (count >= 0) {
      data = data.subspan(static_cast<std::size_t>(count));
      continue;
    }
    if (errno == EINTR) {
      continue;
    }
    if (errno != EAGAIN) {
      throw_errno(errno, "serial write failed");
    }
    const auto left =
      std::chrono::ceil<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
    if (left.count() <= 0) {
      throw_errno(ETIMEDOUT, "serial write timed out");
    }
    pollfd request{.fd = fd_, .events = POLLOUT, .revents = 0};
    if (::poll(&request, 1, static_cast<int>(left.count())) < 0 && errno != EINTR) {
      throw_errno(errno, "serial poll failed");
    }
  }
}

}  // namespace r550_serial
