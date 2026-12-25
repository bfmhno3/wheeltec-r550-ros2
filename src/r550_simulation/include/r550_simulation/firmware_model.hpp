// The motion behaviour of the controller firmware, for tests and simulation only. It follows
// crates/core of wheeltec-r550-rs; change it only to follow that repository.

#ifndef R550_SIMULATION_FIRMWARE_MODEL_HPP_
#define R550_SIMULATION_FIRMWARE_MODEL_HPP_

#include <array>
#include <cstdint>
#include <numbers>
#include <optional>

#include "r550_base/protocol.hpp"

namespace r550_simulation
{

/// Body velocity in the ROS frame.
using Velocity = r550_base::Command;
/// Rim speeds of wheels A, B and C in m/s.
using WheelSpeeds = std::array<double, 3>;

constexpr double control_period_s = 0.01;
constexpr double wheel_diameter_m = 0.060;
constexpr double base_radius_m = 0.109;
constexpr double counts_per_wheel_rev = 60000.0;
constexpr double meters_per_count = std::numbers::pi * wheel_diameter_m / counts_per_wheel_rev;
constexpr double max_wheel_speed_m_s = 1.0;
constexpr double command_timeout_s = 0.5;

WheelSpeeds inverse(const Velocity & velocity);
Velocity forward(const WheelSpeeds & wheels);
/// Scales all wheels by one factor so that none exceeds `max_m_s`.
WheelSpeeds limit_wheel_speeds(WheelSpeeds wheels, double max_m_s);

/// Acceleration limiting that keeps the direction of planar motion.
class VelocityRamp
{
public:
  /// Advances one control period toward `target`.
  Velocity step(const Velocity & target);
  void reset() { current_ = {}; }

private:
  Velocity current_;
};

/// Dead reckoning from the wheel encoders.
struct Odometry
{
  std::array<std::int32_t, 3> counts{};
  double x_m{};
  double y_m{};
  /// In (-pi, pi].
  double yaw_rad{};

  void update(const std::array<std::int32_t, 3> & delta_counts);
};

class FirmwareModel
{
public:
  void command(const Velocity & velocity, double now_s);
  void set_enabled(bool enabled) { enabled_ = enabled; }

  /// Advances one control period and returns the wheel-limited target velocity. The robot moves
  /// with `measured`, or exactly as asked without it.
  Velocity step(double now_s, const std::optional<Velocity> & measured = std::nullopt);

  [[nodiscard]] bool command_alive(double now_s) const;
  [[nodiscard]] bool enabled() const { return enabled_; }
  [[nodiscard]] const Velocity & measured() const { return measured_; }
  [[nodiscard]] const Odometry & odometry() const { return odometry_; }
  [[nodiscard]] r550_base::MotionState state() const { return state_; }

private:
  VelocityRamp ramp_;
  Odometry odometry_;
  Velocity command_;
  std::optional<double> command_time_s_;
  Velocity measured_;
  /// Encoder counts not yet reported, below one per wheel.
  std::array<double, 3> residual_counts_{};
  r550_base::MotionState state_{r550_base::MotionState::kIdle};
  bool enabled_{true};
};

}  // namespace r550_simulation

#endif  // R550_SIMULATION_FIRMWARE_MODEL_HPP_
