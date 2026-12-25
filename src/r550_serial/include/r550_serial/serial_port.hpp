#ifndef R550_SERIAL_SERIAL_PORT_HPP_
#define R550_SERIAL_SERIAL_PORT_HPP_

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

namespace r550_serial
{

/// A raw 8N1 serial port that reports unplugging as an error, so the owner can reopen it.
class SerialPort
{
public:
  /// Opens and locks `path`. `baud` is 115200 or 230400.
  /// Throws std::system_error, or std::invalid_argument for another baud rate.
  SerialPort(const std::string & path, unsigned baud);
  ~SerialPort();
  SerialPort(SerialPort && other) noexcept;
  SerialPort & operator=(SerialPort && other) noexcept;
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  /// Non-blocking; returns 0 when nothing is available.
  /// Throws std::system_error on hangup or error.
  std::size_t read(std::span<std::uint8_t> buffer);

  /// Waits up to 50 ms for room. Throws std::system_error on error or timeout.
  void write(std::span<const std::uint8_t> data);

private:
  int fd_{-1};
};

}  // namespace r550_serial

#endif  // R550_SERIAL_SERIAL_PORT_HPP_
