// Publishes the scans of a Leishen N10 and switches its motor.

#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <system_error>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "r550_lidar/n10.hpp"
#include "r550_serial/serial_port.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace r550_lidar
{
namespace
{

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticStatus;
using SteadyClock = std::chrono::steady_clock;

constexpr unsigned baud = 230400;
constexpr auto read_period = 5ms;
constexpr auto reopen_period = 1s;
constexpr auto scan_timeout = 1s;

std::array<std::uint8_t, 188> motor_command(bool on)
{
  std::array<std::uint8_t, 188> command{};
  command[0] = 0xA5;
  command[1] = 0x5A;
  command[2] = 0x55;
  command[184] = on ? 0x01 : 0x03;
  command[185] = on ? 0x01 : 0x00;
  command[186] = 0xFA;
  command[187] = 0xFB;
  return command;
}

class N10Node : public rclcpp::Node
{
public:
  N10Node() : Node("n10"), updater_(this)
  {
    port_path_ = declare_parameter("port", "/dev/r550_lidar", describe("Serial device"));
    frame_id_ = declare_parameter("frame_id", "lidar_link", describe("Frame of the scan"));
    range_min_m_ =
      declare_parameter("range_min_m", 0.10, describe("Shorter returns are dropped, in m"));
    range_max_m_ =
      declare_parameter("range_max_m", 12.0, describe("Longer returns are dropped, in m"));
    assembler_ = ScanAssembler(range_min_m_, range_max_m_);

    scan_publisher_ =
      create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    motor_service_ = create_service<std_srvs::srv::SetBool>(
      "~/set_motor", [this](
                       const std_srvs::srv::SetBool::Request::SharedPtr & request,
                       const std_srvs::srv::SetBool::Response::SharedPtr & response) {
        response->success = set_motor(request->data);
        response->message = response->success ? "" : "port closed";
      });

    updater_.setHardwareID("N10");
    updater_.add("scan", this, &N10Node::diagnose);
    timer_ = create_wall_timer(read_period, [this] { read(); });
  }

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
    } catch (const std::system_error & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), steady_clock_, 10000, "%s", error.what());
      return;
    }
    RCLCPP_INFO(get_logger(), "opened %s", port_path_.c_str());
    decoder_ = {};
    assembler_.reset();
    set_motor(true);
  }

  void close(const std::system_error & error)
  {
    RCLCPP_ERROR_THROTTLE(get_logger(), steady_clock_, 10000, "%s", error.what());
    port_.reset();
    next_open_ = SteadyClock::now() + reopen_period;
  }

  bool set_motor(bool on)
  {
    if (!port_) {
      return false;
    }
    try {
      port_->write(motor_command(on));
    } catch (const std::system_error & error) {
      close(error);
      return false;
    }
    motor_on_ = on;
    last_scan_ = SteadyClock::now();
    if (!on) {
      assembler_.reset();
    }
    return true;
  }

  void read()
  {
    if (!port_) {
      open();
      return;
    }
    std::array<std::uint8_t, 1024> buffer{};
    auto & port = *port_;
    try {
      while (const std::size_t count = port.read(buffer)) {
        for (std::size_t i = 0; i < count; ++i) {
          const auto packet = decoder_.push(buffer[i]);
          if (packet && motor_on_) {
            if (const auto scan = assembler_.add(*packet, now().seconds())) {
              publish(*scan);
            }
          }
        }
      }
    } catch (const std::system_error & error) {
      close(error);
    }
  }

  void publish(const Scan & scan)
  {
    sensor_msgs::msg::LaserScan message;
    message.header.stamp = rclcpp::Time(static_cast<std::int64_t>(scan.stamp_s * 1e9));
    message.header.frame_id = frame_id_;
    message.angle_min = static_cast<float>(scan_angle_min_rad);
    message.angle_increment = static_cast<float>(scan_angle_increment_rad);
    message.angle_max =
      static_cast<float>(scan_angle_min_rad + (scan_bins - 1) * scan_angle_increment_rad);
    // Beams turn clockwise while the angles increase counter-clockwise, so there is no single
    // increment to give; the stamp is the middle of the revolution instead.
    message.time_increment = 0.0F;
    message.scan_time = static_cast<float>(scan.scan_time_s);
    message.range_min = static_cast<float>(range_min_m_);
    message.range_max = static_cast<float>(range_max_m_);
    message.ranges.assign(scan.ranges.begin(), scan.ranges.end());
    message.intensities.assign(scan.intensities.begin(), scan.intensities.end());
    scan_publisher_->publish(message);
    last_scan_ = SteadyClock::now();
  }

  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    if (!port_) {
      status.summary(DiagnosticStatus::ERROR, "port closed: " + port_path_);
    } else if (!motor_on_) {
      status.summary(DiagnosticStatus::OK, "motor stopped");
    } else if (SteadyClock::now() - last_scan_ > scan_timeout) {
      status.summary(DiagnosticStatus::ERROR, "no scan");
    } else {
      status.summary(DiagnosticStatus::OK, "ok");
    }
  }

  std::string port_path_;
  std::string frame_id_;
  double range_min_m_{};
  double range_max_m_{};

  std::optional<r550_serial::SerialPort> port_;
  N10Decoder decoder_;
  ScanAssembler assembler_{0.0, 0.0};
  bool motor_on_{};
  SteadyClock::time_point next_open_;
  SteadyClock::time_point last_scan_;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  diagnostic_updater::Updater updater_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_publisher_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr motor_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace r550_lidar

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<r550_lidar::N10Node>());
  rclcpp::shutdown();
  return 0;
}
