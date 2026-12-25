// Publishes the pose of the object that the laser scanner tracks.

#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "r550_following/laser_target.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace r550_following
{
namespace
{

class LaserTargetNode : public rclcpp::Node
{
public:
  LaserTargetNode() : Node("laser_target")
  {
    max_range_m_ = declare_parameter(
      "max_range_m", 3.0, describe("Objects further away are not followed, in m"));
    const double gate_m = declare_parameter(
      "gate_m", 0.4, describe("Largest step of the target between two scans, in m"));
    tracker_ = TargetTracker(gate_m);
    publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>("follow/laser/pose", 1);
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan & scan) { on_scan(scan); });
  }

private:
  static rcl_interfaces::msg::ParameterDescriptor describe(const std::string & text)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = text;
    descriptor.read_only = true;
    return descriptor;
  }

  void on_scan(const sensor_msgs::msg::LaserScan & scan)
  {
    const ScanView view{
      .angle_min_rad = scan.angle_min,
      .angle_increment_rad = scan.angle_increment,
      .ranges = scan.ranges};
    const auto target =
      tracker_.update(find_objects(view, max_range_m_), rclcpp::Time(scan.header.stamp).seconds());
    if (!target) {
      return;
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header = scan.header;
    pose.pose.position.x = target->x_m;
    pose.pose.position.y = target->y_m;
    publisher_->publish(pose);
  }

  double max_range_m_{};
  TargetTracker tracker_{0.0};
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

}  // namespace
}  // namespace r550_following

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<r550_following::LaserTargetNode>());
  rclcpp::shutdown();
  return 0;
}
