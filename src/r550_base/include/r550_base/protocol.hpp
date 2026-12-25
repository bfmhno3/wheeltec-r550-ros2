// The serial protocol of the controller, described in docs/protocol.md of wheeltec-r550-rs.
//
// Frame: COBS(payload || crc16_le) || 0x00, all fields little-endian.

#ifndef R550_BASE_PROTOCOL_HPP_
#define R550_BASE_PROTOCOL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>
#include <vector>

namespace r550_base
{

/// Velocity command in the ROS frame: x forward, y left, z counter-clockwise.
struct Command
{
  double vx_m_s{};
  double vy_m_s{};
  double wz_rad_s{};
};

enum class CommandSource : std::uint8_t
{
  kNone,
  kPs2,
  kRc,
  kBluetooth,
  kUsart3,
  kUsart1,
  kUart5,
  kCan,
};

enum class MotionState : std::uint8_t
{
  kSwitchOff,
  kStalled,
  kLowBattery,
  kCalibrating,
  kIdle,
  kDriving,
};

/// Bits of State::status.
namespace status_bit
{
constexpr std::uint16_t enable_switch = 1U << 0;
constexpr std::uint16_t motion_allowed = 1U << 1;
constexpr std::uint16_t calibrating = 1U << 2;
constexpr std::uint16_t low_battery = 1U << 3;
constexpr std::uint16_t wheel_a_stalled = 1U << 4;
constexpr std::uint16_t wheel_b_stalled = 1U << 5;
constexpr std::uint16_t wheel_c_stalled = 1U << 6;
constexpr std::uint16_t imu_fault = 1U << 7;
}  // namespace status_bit

/// Periodic state frame. Wheel arrays are [A, B, C].
struct State
{
  std::uint8_t sequence{};
  CommandSource source{};
  std::uint16_t status{};
  std::uint16_t battery_mv{};
  std::uint64_t time_us{};
  std::array<std::int32_t, 3> counts{};
  float x_m{};
  float y_m{};
  float yaw_rad{};
  float vx_m_s{};
  float vy_m_s{};
  float wz_rad_s{};
  std::array<float, 3> gyro_rad_s{};
  std::array<float, 3> accel_m_s2{};
  /// Body to world, w first.
  std::array<float, 4> quaternion{};
};

/// Diagnostics frame: the control loop, the settings and the raw remote inputs.
struct Diagnostics
{
  std::uint8_t sequence{};
  MotionState motion_state{};
  std::uint8_t wheel_drive{};
  std::uint8_t flags{};
  std::uint8_t spin_mode{};
  std::uint8_t battery{};
  std::uint64_t time_us{};
  std::array<std::int16_t, 3> duty{};
  std::uint16_t speed_limit_mm_s{};
  std::array<float, 3> target_m_s{};
  std::array<float, 3> measured_m_s{};
  float command_vx_m_s{};
  float command_vy_m_s{};
  float command_wz_rad_s{};
  float kp{};
  float ki{};
  std::array<std::uint16_t, 4> rc_channels_us{};
  std::uint16_t pad_buttons{};
  /// rx, ry, lx, ly.
  std::array<std::uint8_t, 4> pad_sticks{};
};

/// Wire form including the delimiter. A command with a non-finite component is all zeros.
std::vector<std::uint8_t> encode(const Command & command);
std::vector<std::uint8_t> encode(const State & state);
std::vector<std::uint8_t> encode(const Diagnostics & diagnostics);

using Frame = std::variant<Command, State, Diagnostics>;

/// Reassembles frames from a byte stream. Invalid frames are dropped.
class FrameDecoder
{
public:
  /// Returns the frame when `byte` completes a valid one.
  std::optional<Frame> push(std::uint8_t byte);

private:
  /// The longest frame on the wire without its delimiter.
  static constexpr std::size_t capacity = 95;

  std::array<std::uint8_t, capacity> buffer_{};
  std::size_t size_{};
  bool overflowed_{};
};

}  // namespace r550_base

#endif  // R550_BASE_PROTOCOL_HPP_
