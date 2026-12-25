#include <gtest/gtest.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "r550_serial/serial_port.hpp"

namespace
{

using r550_serial::SerialPort;

class Pty
{
public:
  Pty()
  {
    std::array<char, 256> name{};
    if (::openpty(&master, &slave_, name.data(), nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty failed");
    }
    path = name.data();
  }

  ~Pty()
  {
    close_master();
    ::close(slave_);
  }

  Pty(const Pty &) = delete;
  Pty & operator=(const Pty &) = delete;

  void close_master()
  {
    if (master >= 0) {
      ::close(master);
      master = -1;
    }
  }

  int master{-1};
  std::string path;

private:
  int slave_{-1};
};

// Control characters that a cooked tty would translate or swallow.
const std::vector<std::uint8_t> binary{0x00, 0x0A, 0x0D, 0x11, 0x13, 0x03, 0x04, 0x7F, 0xFF};

std::vector<std::uint8_t> read_some(SerialPort & port, std::size_t expected)
{
  std::vector<std::uint8_t> received;
  std::array<std::uint8_t, 64> buffer{};
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (received.size() < expected && std::chrono::steady_clock::now() < deadline) {
    const auto count = port.read(buffer);
    received.insert(received.end(), buffer.begin(), buffer.begin() + count);
    if (count == 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  return received;
}

TEST(SerialPort, PassesBinaryDataBothWays)
{
  Pty pty;
  SerialPort port(pty.path, 115200);

  std::array<std::uint8_t, 16> nothing{};
  EXPECT_EQ(port.read(nothing), 0U);

  ASSERT_EQ(::write(pty.master, binary.data(), binary.size()), ssize_t(binary.size()));
  EXPECT_EQ(read_some(port, binary.size()), binary);

  port.write(binary);
  std::vector<std::uint8_t> echoed(64);
  const ssize_t count = ::read(pty.master, echoed.data(), echoed.size());
  ASSERT_GE(count, 0);
  echoed.resize(static_cast<std::size_t>(count));
  EXPECT_EQ(echoed, binary);
}

TEST(SerialPort, ReportsAClosedPeer)
{
  Pty pty;
  SerialPort port(pty.path, 230400);
  pty.close_master();
  std::array<std::uint8_t, 16> buffer{};
  EXPECT_THROW(port.read(buffer), std::system_error);
}

TEST(SerialPort, RefusesASecondOwner)
{
  Pty pty;
  SerialPort port(pty.path, 115200);
  EXPECT_THROW(SerialPort(pty.path, 115200), std::system_error);
}

TEST(SerialPort, RejectsAnUnsupportedBaudRate)
{
  Pty pty;
  EXPECT_THROW(SerialPort(pty.path, 9600), std::invalid_argument);
}

}  // namespace
