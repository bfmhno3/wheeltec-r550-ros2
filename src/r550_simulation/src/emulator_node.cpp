// Stands in for the controller board: speaks its serial protocol on a pseudo terminal.

#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <variant>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "r550_base/protocol.hpp"
#include "r550_simulation/firmware_model.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace r550_simulation
{
namespace
{

/// A pseudo terminal whose slave end is reachable through a symlink.
class Port
{
public:
  explicit Port(std::filesystem::path link) : link_(std::move(link))
  {
    std::array<char, 256> name{};
    if (::openpty(&master_, &slave_, name.data(), nullptr, nullptr) != 0) {
      throw std::system_error(errno, std::generic_category(), "openpty failed");
    }
    device_ = name.data();
    // Raw before anyone opens it, or the line discipline echoes our frames back.
    termios settings{};
    ::tcgetattr(slave_, &settings);
    ::cfmakeraw(&settings);
    ::tcsetattr(slave_, TCSANOW, &settings);
    ::fcntl(master_, F_SETFL, O_NONBLOCK);

    if (std::filesystem::is_symlink(link_)) {
      std::filesystem::remove(link_);
    } else if (std::filesystem::exists(link_)) {
      throw std::runtime_error(link_.string() + " exists and is not a symlink");
    }
    std::filesystem::create_symlink(device_, link_);
  }

  ~Port()
  {
    std::error_code error;
    // Another emulator may have taken the link over.
    if (std::filesystem::read_symlink(link_, error) == device_) {
      std::filesystem::remove(link_, error);
    }
    ::close(master_);
    ::close(slave_);
  }

  Port(const Port &) = delete;
  Port & operator=(const Port &) = delete;
  Port(Port &&) = delete;
  Port & operator=(Port &&) = delete;

  /// Returns the number of bytes read, 0 when there is nothing.
  std::size_t read(std::array<std::uint8_t, 256> & buffer) const
  {
    const ssize_t count = ::read(master_, buffer.data(), buffer.size());
    return count > 0 ? static_cast<std::size_t>(count) : 0;
  }

  /// Drops the data while nobody reads the other end.
  void write(const std::vector<std::uint8_t> & data) const
  {
    [[maybe_unused]] const ssize_t count = ::write(master_, data.data(), data.size());
  }

private:
  std::filesystem::path link_;
  std::filesystem::path device_;
  int master_{-1};
  int slave_{-1};
};

class EmulatorNode : public rclcpp::Node
{
public:
  EmulatorNode() : Node("controller_emulator")
  {
    const auto link =
      declare_parameter("port_link", "/tmp/r550_controller", describe("Symlink to the port"));
    const auto plant = declare_parameter(
      "plant", "kinematic", describe("kinematic: moves as asked; gazebo: moves as simulated"));
    battery_mv_ = declare_parameter("battery_mv", 12000, describe("Battery voltage in mV"));
    declare_parameter("enable_switch", true);
    if (plant != "kinematic" && plant != "gazebo") {
      throw std::invalid_argument("unknown plant " + plant);
    }
    gazebo_ = plant == "gazebo";
    port_ = std::make_unique<Port>(link);

    if (gazebo_) {
      velocity_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>("sim/cmd_vel", 10);
      odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        "sim/odom", 10, [this](const nav_msgs::msg::Odometry & message) {
          const auto & twist = message.twist.twist;
          sim_velocity_ = Velocity{
            .vx_m_s = twist.linear.x, .vy_m_s = twist.linear.y, .wz_rad_s = twist.angular.z};
          sim_velocity_time_s_ = time_s();
        });
      imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        "sim/imu", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu & message) { imu_ = message; });
    }
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(control_period_s), [this] { tick(); });
  }

private:
  static rcl_interfaces::msg::ParameterDescriptor describe(const std::string & text)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = text;
    descriptor.read_only = true;
    return descriptor;
  }

  /// Time since the emulated boot.
  [[nodiscard]] double time_s() const { return static_cast<double>(ticks_) * control_period_s; }

  void tick()
  {
    ++ticks_;
    receive();
    model_.set_enabled(get_parameter("enable_switch").as_bool());

    std::optional<Velocity> measured;
    if (gazebo_) {
      const bool fresh = time_s() - sim_velocity_time_s_ < command_timeout_s;
      measured = fresh ? sim_velocity_ : Velocity{};
    }
    const Velocity target = model_.step(time_s(), measured);
    if (gazebo_) {
      geometry_msgs::msg::TwistStamped message;
      message.header.stamp = now();
      message.twist.linear.x = target.vx_m_s;
      message.twist.linear.y = target.vy_m_s;
      message.twist.angular.z = target.wz_rad_s;
      velocity_publisher_->publish(message);
    }
    if (ticks_ % 2 == 0) {
      report(target);
    }
  }

  void receive()
  {
    std::array<std::uint8_t, 256> buffer{};
    while (const std::size_t count = port_->read(buffer)) {
      for (std::size_t i = 0; i < count; ++i) {
        const auto frame = decoder_.push(buffer[i]);
        if (!frame) {
          continue;
        }
        if (const auto * command = std::get_if<r550_base::Command>(&*frame)) {
          command_ = *command;
          model_.command(command_, time_s());
        }
      }
    }
  }

  void report(const Velocity & target)
  {
    const auto & odometry = model_.odometry();
    const auto & velocity = model_.measured();
    const bool enabled = model_.enabled();

    r550_base::State state;
    state.sequence = sequence_;
    state.status =
      enabled ? r550_base::status_bit::enable_switch | r550_base::status_bit::motion_allowed : 0;
    state.battery_mv = static_cast<std::uint16_t>(battery_mv_);
    state.time_us = ticks_ * 10000;
    state.counts = odometry.counts;
    state.x_m = static_cast<float>(odometry.x_m);
    state.y_m = static_cast<float>(odometry.y_m);
    state.yaw_rad = static_cast<float>(odometry.yaw_rad);
    state.vx_m_s = static_cast<float>(velocity.vx_m_s);
    state.vy_m_s = static_cast<float>(velocity.vy_m_s);
    state.wz_rad_s = static_cast<float>(velocity.wz_rad_s);
    if (imu_) {
      const auto & q = imu_->orientation;
      const auto & w = imu_->angular_velocity;
      const auto & a = imu_->linear_acceleration;
      state.gyro_rad_s = {float(w.x), float(w.y), float(w.z)};
      state.accel_m_s2 = {float(a.x), float(a.y), float(a.z)};
      state.quaternion = {float(q.w), float(q.x), float(q.y), float(q.z)};
    } else {
      state.gyro_rad_s = {0.0F, 0.0F, state.wz_rad_s};
      state.accel_m_s2 = {0.0F, 0.0F, 9.80665F};
      state.quaternion = {
        std::cos(state.yaw_rad / 2.0F), 0.0F, 0.0F, std::sin(state.yaw_rad / 2.0F)};
    }

    r550_base::Diagnostics diagnostics;
    diagnostics.sequence = sequence_++;
    diagnostics.motion_state = model_.state();
    // 1 brake, 2 duty.
    diagnostics.wheel_drive = model_.state() == r550_base::MotionState::kDriving ? 2 : 1;
    // Bit 1: a command is alive.
    diagnostics.flags = model_.command_alive(time_s()) ? 2 : 0;
    diagnostics.time_us = state.time_us;
    const WheelSpeeds target_wheels = inverse(target);
    const WheelSpeeds measured_wheels = inverse(velocity);
    for (std::size_t i = 0; i < target_wheels.size(); ++i) {
      diagnostics.target_m_s[i] = static_cast<float>(target_wheels[i]);
      diagnostics.measured_m_s[i] = static_cast<float>(measured_wheels[i]);
    }
    if (model_.command_alive(time_s())) {
      diagnostics.command_vx_m_s = static_cast<float>(command_.vx_m_s);
      diagnostics.command_vy_m_s = static_cast<float>(command_.vy_m_s);
      diagnostics.command_wz_rad_s = static_cast<float>(command_.wz_rad_s);
      state.source = r550_base::CommandSource::kUsart3;
    }

    port_->write(r550_base::encode(state));
    port_->write(r550_base::encode(diagnostics));
  }

  bool gazebo_{};
  std::int64_t battery_mv_{};
  std::uint64_t ticks_{};
  std::uint8_t sequence_{};
  std::unique_ptr<Port> port_;
  r550_base::FrameDecoder decoder_;
  FirmwareModel model_;
  Velocity command_;
  Velocity sim_velocity_;
  double sim_velocity_time_s_{-command_timeout_s};
  std::optional<sensor_msgs::msg::Imu> imu_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace r550_simulation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<r550_simulation::EmulatorNode>());
  rclcpp::shutdown();
  return 0;
}
