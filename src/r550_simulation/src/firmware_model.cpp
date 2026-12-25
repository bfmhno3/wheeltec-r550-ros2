#include "r550_simulation/firmware_model.hpp"

#include <algorithm>
#include <cmath>

namespace r550_simulation
{
namespace
{

constexpr double linear_accel_m_s2 = 1.0;
constexpr double linear_decel_m_s2 = 2.5;
constexpr double angular_accel_rad_s2 = 5.0;
constexpr double angular_decel_rad_s2 = 12.0;
/// Wheel speeds below this count as standing still.
constexpr double still_m_s = 0.01;

double wrap_angle(double angle_rad) { return std::remainder(angle_rad, 2.0 * std::numbers::pi); }

}  // namespace

WheelSpeeds inverse(const Velocity & velocity)
{
  const double spin = base_radius_m * velocity.wz_rad_s;
  const double x = std::numbers::sqrt3 / 2.0 * velocity.vx_m_s;
  const double y = velocity.vy_m_s / 2.0;
  return {velocity.vy_m_s + spin, -x - y + spin, x - y + spin};
}

Velocity forward(const WheelSpeeds & wheels)
{
  const auto [a, b, c] = wheels;
  return {
    .vx_m_s = (c - b) / std::numbers::sqrt3,
    .vy_m_s = (2.0 * a - b - c) / 3.0,
    .wz_rad_s = (a + b + c) / (3.0 * base_radius_m)};
}

WheelSpeeds limit_wheel_speeds(WheelSpeeds wheels, double max_m_s)
{
  const double peak = std::max({std::abs(wheels[0]), std::abs(wheels[1]), std::abs(wheels[2])});
  if (peak > max_m_s) {
    for (double & wheel : wheels) {
      wheel *= max_m_s / peak;
    }
  }
  return wheels;
}

Velocity VelocityRamp::step(const Velocity & target)
{
  const double dx = target.vx_m_s - current_.vx_m_s;
  const double dy = target.vy_m_s - current_.vy_m_s;
  const bool slowing =
    std::hypot(target.vx_m_s, target.vy_m_s) < std::hypot(current_.vx_m_s, current_.vy_m_s) ||
    target.vx_m_s * current_.vx_m_s + target.vy_m_s * current_.vy_m_s < 0.0;
  const double max = control_period_s * (slowing ? linear_decel_m_s2 : linear_accel_m_s2);
  const double distance = std::hypot(dx, dy);
  if (distance <= max) {
    current_.vx_m_s = target.vx_m_s;
    current_.vy_m_s = target.vy_m_s;
  } else {
    current_.vx_m_s += dx * max / distance;
    current_.vy_m_s += dy * max / distance;
  }

  const double dw = target.wz_rad_s - current_.wz_rad_s;
  const bool spinning_down = std::abs(target.wz_rad_s) < std::abs(current_.wz_rad_s) ||
                             target.wz_rad_s * current_.wz_rad_s < 0.0;
  const double max_w =
    control_period_s * (spinning_down ? angular_decel_rad_s2 : angular_accel_rad_s2);
  current_.wz_rad_s =
    std::abs(dw) <= max_w ? target.wz_rad_s : current_.wz_rad_s + std::copysign(max_w, dw);
  return current_;
}

void Odometry::update(const std::array<std::int32_t, 3> & delta_counts)
{
  WheelSpeeds moved{};
  for (std::size_t i = 0; i < counts.size(); ++i) {
    // The counters wrap like the firmware's.
    counts[i] = static_cast<std::int32_t>(
      static_cast<std::uint32_t>(counts[i]) + static_cast<std::uint32_t>(delta_counts[i]));
    moved[i] = delta_counts[i] * meters_per_count;
  }
  // Forward kinematics is linear, so it maps wheel displacement to body displacement.
  const Velocity step = forward(moved);
  const double heading = yaw_rad + step.wz_rad_s / 2.0;
  x_m += step.vx_m_s * std::cos(heading) - step.vy_m_s * std::sin(heading);
  y_m += step.vx_m_s * std::sin(heading) + step.vy_m_s * std::cos(heading);
  yaw_rad = wrap_angle(yaw_rad + step.wz_rad_s);
}

void FirmwareModel::command(const Velocity & velocity, double now_s)
{
  command_ = velocity;
  command_time_s_ = now_s;
}

bool FirmwareModel::command_alive(double now_s) const
{
  return command_time_s_ && now_s - *command_time_s_ < command_timeout_s;
}

Velocity FirmwareModel::step(double now_s, const std::optional<Velocity> & measured)
{
  const Velocity command = enabled_ && command_alive(now_s) ? command_ : Velocity{};
  Velocity target;
  if (enabled_) {
    target = forward(limit_wheel_speeds(inverse(ramp_.step(command)), max_wheel_speed_m_s));
  } else {
    ramp_.reset();
  }
  measured_ = measured.value_or(target);

  const WheelSpeeds wheels = inverse(measured_);
  std::array<std::int32_t, 3> delta{};
  for (std::size_t i = 0; i < delta.size(); ++i) {
    const double counts = wheels[i] * control_period_s / meters_per_count + residual_counts_[i];
    delta[i] = static_cast<std::int32_t>(counts);
    residual_counts_[i] = counts - delta[i];
  }
  odometry_.update(delta);

  const bool still =
    command.vx_m_s == 0.0 && command.vy_m_s == 0.0 && command.wz_rad_s == 0.0 &&
    std::ranges::all_of(wheels, [](double wheel) { return std::abs(wheel) < still_m_s; });
  if (!enabled_) {
    state_ = r550_base::MotionState::kSwitchOff;
  } else {
    state_ = still ? r550_base::MotionState::kIdle : r550_base::MotionState::kDriving;
  }
  return target;
}

}  // namespace r550_simulation
