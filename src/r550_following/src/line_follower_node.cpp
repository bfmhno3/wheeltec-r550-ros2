// Drives along a coloured line on the floor while enabled.

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "cv_bridge/cv_bridge.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "r550_following/line_detector.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace r550_following
{
namespace
{

using std_srvs::srv::SetBool;

constexpr double speed_m_s = 0.15;
/// Turn rate in rad/s with the line at the edge of the image.
constexpr double turn_rad_s = 1.0;
constexpr double max_image_age_s = 0.3;

class LineFollowerNode : public rclcpp::Node
{
public:
  LineFollowerNode() : Node("line_follower")
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = "Colour of the line: red, green, blue, yellow or black";
    descriptor.read_only = true;
    const auto name = declare_parameter("color", "red", descriptor);
    const auto color = line_color(name);
    if (!color) {
      throw std::invalid_argument("unknown color " + name);
    }
    color_ = *color;

    publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel/app", 10);
    service_ = create_service<SetBool>(
      "~/enable", [this](
                    const SetBool::Request::SharedPtr & request,
                    const SetBool::Response::SharedPtr & response) {
        if (enabled_ && !request->data) {
          drive(0.0, 0.0);
        }
        enabled_ = request->data;
        response->success = true;
      });
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
      "camera/image_raw", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & image) { on_image(image); });
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & message)
  {
    if (!enabled_ || (now() - message->header.stamp).seconds() > max_image_age_s) {
      return;
    }
    const auto offset = line_offset(cv_bridge::toCvShare(message, "bgr8")->image, color_);
    if (offset) {
      drive(speed_m_s * (1.0 - std::abs(*offset)), -turn_rad_s * *offset);
    } else {
      drive(0.0, 0.0);
    }
  }

  void drive(double vx_m_s, double wz_rad_s)
  {
    geometry_msgs::msg::TwistStamped command;
    command.header.stamp = now();
    command.header.frame_id = "base_footprint";
    command.twist.linear.x = vx_m_s;
    command.twist.angular.z = wz_rad_s;
    publisher_->publish(command);
  }

  LineColor color_{};
  bool enabled_{};
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr publisher_;
  rclcpp::Service<SetBool>::SharedPtr service_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
};

}  // namespace
}  // namespace r550_following

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<r550_following::LineFollowerNode>());
  rclcpp::shutdown();
  return 0;
}
