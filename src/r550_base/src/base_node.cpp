// Owns the serial port to the controller: sends cmd_vel and publishes what the controller reports.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <system_error>
#include <variant>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "r550_base/protocol.hpp"
#include "r550_serial/serial_port.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace r550_base
{
namespace
{

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticStatus;
using SteadyClock = std::chrono::steady_clock;

constexpr unsigned baud = 115200;
constexpr auto read_period = 10ms;
constexpr auto send_period = 50ms;
constexpr auto reopen_period = 1s;
constexpr auto state_timeout = 500ms;
constexpr auto battery_period = 1s;
constexpr double counts_per_revolution = 60000.0;

template <std::size_t Size>
void set_diagonal(
  std::array<double, Size * Size> & covariance, const std::array<double, Size> & values)
{
  for (std::size_t i = 0; i < Size; ++i) {
    covariance[i * (Size + 1)] = values[i];
  }
}

class BaseNode : public rclcpp::Node
{
public:
  BaseNode() : Node("base"), updater_(this)
  {
    port_path_ = declare_parameter("port", "/dev/r550_controller", describe("Serial device"));
    cmd_vel_timeout_ = std::chrono::milliseconds(declare_parameter(
      "cmd_vel_timeout_ms", 500, describe("Age in ms after which cmd_vel is replaced by zero")));
    odom_frame_ = declare_parameter("odom_frame", "odom", describe("Frame of the wheel odometry"));
    base_frame_ = declare_parameter("base_frame", "base_footprint", describe("Robot frame"));
    imu_frame_ = declare_parameter("imu_frame", "controller_link", describe("Frame of the IMU"));

    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>("wheel_odom", 10);
    joint_publisher_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
    battery_publisher_ = create_publisher<sensor_msgs::msg::BatteryState>("battery_state", 10);
    command_subscription_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped & message) {
        const auto & twist = message.twist;
        command_ = {
          .vx_m_s = twist.linear.x, .vy_m_s = twist.linear.y, .wz_rad_s = twist.angular.z};
        command_time_ = SteadyClock::now();
      });

    updater_.setHardwareID("C30D");
    updater_.add("controller", this, &BaseNode::diagnose);

    read_timer_ = create_wall_timer(read_period, [this] { read(); });
    send_timer_ = create_wall_timer(send_period, [this] { send(); });
  }

  ~BaseNode() override
  {
    if (port_) {
      try {
        port_->write(encode(Command{}));
      } catch (const std::system_error & error) {
        // The controller stops on its own when commands time out.
        RCLCPP_WARN(get_logger(), "%s", error.what());
      }
    }
  }

  BaseNode(const BaseNode &) = delete;
  BaseNode & operator=(const BaseNode &) = delete;
  BaseNode(BaseNode &&) = delete;
  BaseNode & operator=(BaseNode &&) = delete;

private:
  static rcl_interfaces::msg::ParameterDescriptor describe(const std::string & text)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = text;
    descriptor.read_only = true;
    return descriptor;
  }

  void open()
  {
    if (SteadyClock::now() < next_open_) {
      return;
    }
    next_open_ = SteadyClock::now() + reopen_period;
    try {
      port_.emplace(port_path_, baud);
      decoder_ = {};
      RCLCPP_INFO(get_logger(), "opened %s", port_path_.c_str());
    } catch (const std::system_error & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), steady_clock_, 10000, "%s", error.what());
    }
  }

  void close(const std::system_error & error)
  {
    RCLCPP_ERROR_THROTTLE(get_logger(), steady_clock_, 10000, "%s", error.what());
    port_.reset();
    next_open_ = SteadyClock::now() + reopen_period;
  }

  void read()
  {
    if (!port_) {
      open();
      return;
    }
    std::array<std::uint8_t, 512> buffer{};
    auto & port = *port_;
    try {
      while (const std::size_t count = port.read(buffer)) {
        for (std::size_t i = 0; i < count; ++i) {
          if (const auto frame = decoder_.push(buffer[i])) {
            handle(*frame);
          }
        }
      }
    } catch (const std::system_error & error) {
      close(error);
    }
  }

  void send()
  {
    if (!port_) {
      return;
    }
    const bool fresh = command_time_ && SteadyClock::now() - *command_time_ < cmd_vel_timeout_;
    try {
      port_->write(encode(fresh ? command_ : Command{}));
    } catch (const std::system_error & error) {
      close(error);
    }
  }

  void handle(const Frame & frame)
  {
    if (const auto * state = std::get_if<State>(&frame)) {
      publish(*state);
    } else if (const auto * diagnostics = std::get_if<Diagnostics>(&frame)) {
      motion_state_ = diagnostics->motion_state;
    }
  }

  void publish(const State & state)
  {
    if (last_state_ && state.time_us < last_state_->time_us) {
      RCLCPP_WARN(get_logger(), "controller restarted");
    }
    last_state_ = state;
    last_state_time_ = SteadyClock::now();
    const auto stamp = now();

    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = odom_frame_;
    odometry.child_frame_id = base_frame_;
    odometry.pose.pose.position.x = state.x_m;
    odometry.pose.pose.position.y = state.y_m;
    odometry.pose.pose.orientation.z = std::sin(state.yaw_rad / 2.0);
    odometry.pose.pose.orientation.w = std::cos(state.yaw_rad / 2.0);
    odometry.twist.twist.linear.x = state.vx_m_s;
    odometry.twist.twist.linear.y = state.vy_m_s;
    odometry.twist.twist.angular.z = state.wz_rad_s;
    set_diagonal(odometry.pose.covariance, std::array{1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2});
    set_diagonal(odometry.twist.covariance, std::array{4e-4, 4e-4, 1e6, 1e6, 1e6, 1e-2});
    odom_publisher_->publish(odometry);

    sensor_msgs::msg::JointState joints;
    joints.header.stamp = stamp;
    joints.name = {"wheel_a_joint", "wheel_b_joint", "wheel_c_joint"};
    for (const auto count : state.counts) {
      joints.position.push_back(count * 2.0 * std::numbers::pi / counts_per_revolution);
    }
    joint_publisher_->publish(joints);

    if ((state.status & (status_bit::calibrating | status_bit::imu_fault)) == 0) {
      sensor_msgs::msg::Imu imu;
      imu.header.stamp = stamp;
      imu.header.frame_id = imu_frame_;
      imu.orientation.w = state.quaternion[0];
      imu.orientation.x = state.quaternion[1];
      imu.orientation.y = state.quaternion[2];
      imu.orientation.z = state.quaternion[3];
      imu.angular_velocity.x = state.gyro_rad_s[0];
      imu.angular_velocity.y = state.gyro_rad_s[1];
      imu.angular_velocity.z = state.gyro_rad_s[2];
      imu.linear_acceleration.x = state.accel_m_s2[0];
      imu.linear_acceleration.y = state.accel_m_s2[1];
      imu.linear_acceleration.z = state.accel_m_s2[2];
      set_diagonal(imu.orientation_covariance, std::array{1e-4, 1e-4, 1e-1});
      set_diagonal(imu.angular_velocity_covariance, std::array{1e-4, 1e-4, 1e-4});
      set_diagonal(imu.linear_acceleration_covariance, std::array{1e-2, 1e-2, 1e-2});
      imu_publisher_->publish(imu);
    }

    if (SteadyClock::now() >= next_battery_) {
      next_battery_ = SteadyClock::now() + battery_period;
      constexpr float unmeasured = std::numeric_limits<float>::quiet_NaN();
      sensor_msgs::msg::BatteryState battery;
      battery.header.stamp = stamp;
      battery.voltage = static_cast<float>(state.battery_mv) / 1000.0F;
      battery.present = true;
      battery.temperature = unmeasured;
      battery.current = unmeasured;
      battery.charge = unmeasured;
      battery.capacity = unmeasured;
      battery.design_capacity = unmeasured;
      battery.percentage = unmeasured;
      battery_publisher_->publish(battery);
    }
  }

  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    if (!port_) {
      status.summary(DiagnosticStatus::ERROR, "port closed: " + port_path_);
      return;
    }
    if (!last_state_ || SteadyClock::now() - last_state_time_ > state_timeout) {
      status.summary(DiagnosticStatus::ERROR, "no state from the controller");
      return;
    }

    static constexpr std::array bit_names{"enable switch",   "motion allowed",  "calibrating",
                                          "low battery",     "wheel A stalled", "wheel B stalled",
                                          "wheel C stalled", "IMU fault"};
    static constexpr std::array source_names{"none",   "PS2",    "RC",    "Bluetooth",
                                             "USART3", "USART1", "UART5", "CAN"};
    static constexpr std::array state_names{"switch off",  "stalled", "low battery",
                                            "calibrating", "idle",    "driving"};
    const std::uint16_t bits = last_state_->status;
    const auto any = [bits](int mask) { return (bits & mask) != 0; };

    status.summary(DiagnosticStatus::OK, "ok");
    if (!any(status_bit::enable_switch)) {
      status.mergeSummary(DiagnosticStatus::WARN, "enable switch off");
    }
    if (any(status_bit::low_battery)) {
      status.mergeSummary(DiagnosticStatus::WARN, "low battery");
    }
    if (any(status_bit::calibrating)) {
      status.mergeSummary(DiagnosticStatus::WARN, "calibrating the gyroscope");
    }
    if (any(
          status_bit::wheel_a_stalled | status_bit::wheel_b_stalled |
          status_bit::wheel_c_stalled)) {
      status.mergeSummary(DiagnosticStatus::ERROR, "wheel stalled");
    }
    if (any(status_bit::imu_fault)) {
      status.mergeSummary(DiagnosticStatus::ERROR, "IMU fault");
    }

    if (motion_state_) {
      status.add("motion state", state_names[static_cast<std::size_t>(*motion_state_)]);
    }
    status.add("command source", source_names[static_cast<std::size_t>(last_state_->source)]);
    status.add("battery V", last_state_->battery_mv / 1000.0);
    for (std::size_t bit = 0; bit < bit_names.size(); ++bit) {
      status.add(bit_names[bit], any(1 << bit));
    }
  }

  std::string port_path_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string imu_frame_;
  std::chrono::milliseconds cmd_vel_timeout_{};

  std::optional<r550_serial::SerialPort> port_;
  FrameDecoder decoder_;
  SteadyClock::time_point next_open_;
  SteadyClock::time_point next_battery_;
  Command command_;
  std::optional<SteadyClock::time_point> command_time_;
  std::optional<State> last_state_;
  SteadyClock::time_point last_state_time_;
  std::optional<MotionState> motion_state_;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  diagnostic_updater::Updater updater_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr command_subscription_;
  rclcpp::TimerBase::SharedPtr read_timer_;
  rclcpp::TimerBase::SharedPtr send_timer_;
};

}  // namespace
}  // namespace r550_base

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<r550_base::BaseNode>());
  rclcpp::shutdown();
  return 0;
}
