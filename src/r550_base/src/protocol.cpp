#include "r550_base/protocol.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <type_traits>
#include <utility>

namespace r550_base
{
namespace
{

constexpr std::uint8_t protocol_version = 1;
constexpr std::uint8_t type_command = 0x01;
constexpr std::uint8_t type_state = 0x81;
constexpr std::uint8_t type_diagnostics = 0x82;
// Payload lengths, without the CRC.
constexpr std::size_t command_size = 8;
constexpr std::size_t state_size = 92;
constexpr std::size_t diagnostics_size = 82;
constexpr std::size_t crc_size = 2;
constexpr double milli = 1000.0;

/// CRC-16/CCITT-FALSE.
std::uint16_t crc16(std::span<const std::uint8_t> data)
{
  std::uint16_t crc = 0xFFFF;
  for (const std::uint8_t byte : data) {
    crc ^= static_cast<std::uint16_t>(byte << 8);
    for (int bit = 0; bit < 8; ++bit) {
      const bool carry = (crc & 0x8000) != 0;
      crc = static_cast<std::uint16_t>(crc << 1);
      if (carry) {
        crc ^= 0x1021;
      }
    }
  }
  return crc;
}

template <std::size_t Size>
using Unsigned = std::conditional_t<
  Size == 1, std::uint8_t,
  std::conditional_t<
    Size == 2, std::uint16_t, std::conditional_t<Size == 4, std::uint32_t, std::uint64_t>>>;

/// Appends little-endian fields to a payload.
struct Writer
{
  std::vector<std::uint8_t> bytes;

  template <typename T>
  void operator()(const T & value)
  {
    const auto raw = std::bit_cast<Unsigned<sizeof(T)>>(value);
    for (std::size_t i = 0; i < sizeof(T); ++i) {
      bytes.push_back(static_cast<std::uint8_t>(raw >> (8 * i)));
    }
  }

  template <typename T, std::size_t Count>
  void operator()(const std::array<T, Count> & values)
  {
    for (const T & value : values) {
      (*this)(value);
    }
  }
};

/// Reads little-endian fields; the caller checks the payload length first.
struct Reader
{
  std::span<const std::uint8_t> bytes;

  template <typename T>
  void operator()(T & value)
  {
    Unsigned<sizeof(T)> raw = 0;
    for (std::size_t i = 0; i < sizeof(T); ++i) {
      raw |= static_cast<Unsigned<sizeof(T)>>(Unsigned<sizeof(T)>{bytes[i]} << (8 * i));
    }
    value = std::bit_cast<T>(raw);
    bytes = bytes.subspan(sizeof(T));
  }

  template <typename T, std::size_t Count>
  void operator()(std::array<T, Count> & values)
  {
    for (T & value : values) {
      (*this)(value);
    }
  }
};

// The fields after the type byte, in wire order, shared by encoding and decoding.
template <typename Archive, typename Report>
  requires std::is_same_v<std::remove_const_t<Report>, State>
void visit(Archive & archive, Report & state)
{
  archive(state.sequence);
  archive(state.source);
  archive(state.status);
  archive(state.battery_mv);
  archive(state.time_us);
  archive(state.counts);
  archive(state.x_m);
  archive(state.y_m);
  archive(state.yaw_rad);
  archive(state.vx_m_s);
  archive(state.vy_m_s);
  archive(state.wz_rad_s);
  archive(state.gyro_rad_s);
  archive(state.accel_m_s2);
  archive(state.quaternion);
}

template <typename Archive, typename Report>
  requires std::is_same_v<std::remove_const_t<Report>, Diagnostics>
void visit(Archive & archive, Report & diagnostics)
{
  archive(diagnostics.sequence);
  archive(diagnostics.motion_state);
  archive(diagnostics.wheel_drive);
  archive(diagnostics.flags);
  archive(diagnostics.spin_mode);
  archive(diagnostics.battery);
  archive(diagnostics.time_us);
  archive(diagnostics.duty);
  archive(diagnostics.speed_limit_mm_s);
  archive(diagnostics.target_m_s);
  archive(diagnostics.measured_m_s);
  archive(diagnostics.command_vx_m_s);
  archive(diagnostics.command_vy_m_s);
  archive(diagnostics.command_wz_rad_s);
  archive(diagnostics.kp);
  archive(diagnostics.ki);
  archive(diagnostics.rc_channels_us);
  archive(diagnostics.pad_buttons);
  archive(diagnostics.pad_sticks);
}

/// Appends the CRC, applies COBS and appends the delimiter.
std::vector<std::uint8_t> frame(Writer payload)
{
  payload(crc16(payload.bytes));

  // Every payload is shorter than 254 bytes, so COBS adds exactly one byte.
  std::vector<std::uint8_t> wire{0};
  wire.reserve(payload.bytes.size() + 2);
  std::size_t code_at = 0;
  for (const std::uint8_t byte : payload.bytes) {
    if (byte == 0) {
      wire[code_at] = static_cast<std::uint8_t>(wire.size() - code_at);
      code_at = wire.size();
    }
    wire.push_back(byte);
  }
  wire[code_at] = static_cast<std::uint8_t>(wire.size() - code_at);
  wire.push_back(0);
  return wire;
}

/// Decodes COBS into `out` and returns the length, or nothing if malformed or too long.
std::optional<std::size_t> cobs_decode(
  std::span<const std::uint8_t> encoded, std::span<std::uint8_t> out)
{
  std::size_t size = 0;
  while (!encoded.empty()) {
    const std::size_t code = encoded.front();
    if (code == 0 || code > encoded.size() || size + code - 1 > out.size()) {
      return std::nullopt;
    }
    std::ranges::copy(encoded.subspan(1, code - 1), out.begin() + static_cast<long>(size));
    size += code - 1;
    encoded = encoded.subspan(code);
    if (code != 0xFF && !encoded.empty()) {
      if (size == out.size()) {
        return std::nullopt;
      }
      out[size++] = 0;
    }
  }
  return size;
}

std::int16_t to_milli(double value)
{
  using Limits = std::numeric_limits<std::int16_t>;
  return static_cast<std::int16_t>(std::clamp(
    std::round(value * milli), static_cast<double>(Limits::min()),
    static_cast<double>(Limits::max())));
}

Writer payload_of(std::uint8_t type)
{
  Writer writer;
  writer(protocol_version);
  writer(type);
  return writer;
}

std::optional<Frame> parse(std::span<const std::uint8_t> payload)
{
  Reader reader{payload};
  std::uint8_t version = 0;
  std::uint8_t type = 0;
  reader(version);
  reader(type);
  if (version != protocol_version) {
    return std::nullopt;
  }

  if (type == type_command && payload.size() == command_size) {
    std::array<std::int16_t, 3> values{};
    reader(values);
    return Command{
      .vx_m_s = values[0] / milli, .vy_m_s = values[1] / milli, .wz_rad_s = values[2] / milli};
  }
  if (type == type_state && payload.size() == state_size) {
    State state;
    visit(reader, state);
    if (state.source > CommandSource::kCan) {
      return std::nullopt;
    }
    return state;
  }
  if (type == type_diagnostics && payload.size() == diagnostics_size) {
    Diagnostics diagnostics;
    visit(reader, diagnostics);
    if (
      diagnostics.motion_state > MotionState::kDriving || diagnostics.wheel_drive > 2 ||
      diagnostics.spin_mode > 2 || diagnostics.battery > 2) {
      return std::nullopt;
    }
    return diagnostics;
  }
  return std::nullopt;
}

}  // namespace

std::vector<std::uint8_t> encode(const Command & command)
{
  const bool finite = std::isfinite(command.vx_m_s) && std::isfinite(command.vy_m_s) &&
                      std::isfinite(command.wz_rad_s);
  Writer payload = payload_of(type_command);
  payload(to_milli(finite ? command.vx_m_s : 0.0));
  payload(to_milli(finite ? command.vy_m_s : 0.0));
  payload(to_milli(finite ? command.wz_rad_s : 0.0));
  return frame(std::move(payload));
}

std::vector<std::uint8_t> encode(const State & state)
{
  Writer payload = payload_of(type_state);
  visit(payload, state);
  return frame(std::move(payload));
}

std::vector<std::uint8_t> encode(const Diagnostics & diagnostics)
{
  Writer payload = payload_of(type_diagnostics);
  visit(payload, diagnostics);
  return frame(std::move(payload));
}

std::optional<Frame> FrameDecoder::push(std::uint8_t byte)
{
  if (byte != 0) {
    if (size_ < buffer_.size()) {
      buffer_[size_++] = byte;
    } else {
      overflowed_ = true;
    }
    return std::nullopt;
  }
  const std::size_t size = std::exchange(size_, 0);
  if (std::exchange(overflowed_, false)) {
    return std::nullopt;
  }

  std::array<std::uint8_t, state_size + crc_size> decoded{};
  const auto length = cobs_decode(std::span(buffer_).first(size), decoded);
  if (!length || *length < 2 + crc_size) {
    return std::nullopt;
  }
  const auto payload = std::span<const std::uint8_t>(decoded).first(*length - crc_size);
  const auto crc = static_cast<std::uint16_t>(decoded[*length - 2] | decoded[*length - 1] << 8);
  if (crc16(payload) != crc) {
    return std::nullopt;
  }
  return parse(payload);
}

}  // namespace r550_base
