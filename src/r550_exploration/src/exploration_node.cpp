// Drives to one frontier after another until the map has none left.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "r550_exploration/frontier.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace r550_exploration
{
namespace
{

using namespace std::chrono_literals;
using nav2_msgs::action::NavigateToPose;
using std_srvs::srv::SetBool;

constexpr const char * base_frame = "base_footprint";
constexpr auto period = 1s;
/// How often a running goal is compared with the current frontiers.
constexpr int review_ticks = 5;
/// A goal with no frontier this close is obsolete.
constexpr double goal_radius_m = 0.5;
/// Reaching the same goal again means that driving there does not remove its frontier.
constexpr double same_goal_m = 0.3;

double distance(const Point & a, const Point & b)
{
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
}

class ExplorationNode : public rclcpp::Node
{
public:
  ExplorationNode() : Node("exploration"), buffer_(get_clock()), listener_(buffer_)
  {
    options_.min_frontier_m =
      declare_parameter("min_frontier_m", 0.3, describe("Shorter frontiers are ignored, in m"));
    options_.gain_weight = declare_parameter(
      "gain_weight", 0.5, describe("Metres of detour that a metre of frontier is worth"));
    options_.blacklist_radius_m = declare_parameter(
      "blacklist_radius_m", 0.3, describe("Radius in m around failed goals to avoid"));

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    active_publisher_ = create_publisher<std_msgs::msg::Bool>("~/active", latched);
    set_active(false);
    map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", latched,
      [this](const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & message) { map_ = message; });
    client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    service_ = create_service<SetBool>(
      "~/enable", [this](
                    const SetBool::Request::SharedPtr & request,
                    const SetBool::Response::SharedPtr & response) {
        enable(request->data);
        response->success = true;
      });
    timer_ = create_wall_timer(period, [this] { tick(); });
  }

private:
  static rcl_interfaces::msg::ParameterDescriptor describe(const std::string & text)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = text;
    descriptor.read_only = true;
    return descriptor;
  }

  void set_active(bool active)
  {
    active_ = active;
    std_msgs::msg::Bool message;
    message.data = active;
    active_publisher_->publish(message);
  }

  void enable(bool enabled)
  {
    if (!enabled && goal_) {
      client_->async_cancel_all_goals();
    }
    goal_.reset();
    ++goal_id_;
    if (enabled) {
      blacklist_.clear();
      reached_.reset();
    }
    set_active(enabled);
  }

  void tick()
  {
    if (!active_ || !map_ || !client_->action_server_is_ready()) {
      return;
    }
    if (goal_ && ++ticks_ < review_ticks) {
      return;
    }
    ticks_ = 0;

    Point robot;
    try {
      const auto transform =
        buffer_.lookupTransform(map_->header.frame_id, base_frame, tf2::TimePointZero);
      robot = {.x_m = transform.transform.translation.x, .y_m = transform.transform.translation.y};
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      return;
    }

    const Grid grid{
      .width = map_->info.width,
      .height = map_->info.height,
      .resolution_m = map_->info.resolution,
      .origin_x_m = map_->info.origin.position.x,
      .origin_y_m = map_->info.origin.position.y,
      .cells = map_->data};
    const auto frontiers = find_frontiers(grid, robot, options_, blacklist_);
    if (!frontiers) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "no free cell of the map near the robot");
      return;
    }
    if (goal_) {
      const bool current = std::ranges::any_of(*frontiers, [this](const Frontier & frontier) {
        return distance(frontier.goal, *goal_) <= goal_radius_m;
      });
      if (current) {
        return;
      }
    }
    if (frontiers->empty()) {
      RCLCPP_INFO(get_logger(), "exploration finished");
      enable(false);
      return;
    }
    send(frontiers->front().goal, robot);
  }

  void send(const Point & target, const Point & robot)
  {
    goal_ = target;
    const std::uint64_t id = ++goal_id_;

    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = map_->header.frame_id;
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = target.x_m;
    goal.pose.pose.position.y = target.y_m;
    const double yaw = std::atan2(target.y_m - robot.y_m, target.x_m - robot.x_m);
    goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback = [this, id](const auto & handle) {
      // Nav2 rejects goals until it is active; try again on the next tick.
      if (!handle && id == goal_id_) {
        goal_.reset();
      }
    };
    options.result_callback = [this, id](const auto & result) {
      if (id != goal_id_) {
        return;
      }
      finished(result.code);
    };
    client_->async_send_goal(goal, options);
  }

  void finished(rclcpp_action::ResultCode code)
  {
    const Point goal = goal_.value_or(Point{});
    goal_.reset();
    if (code == rclcpp_action::ResultCode::ABORTED) {
      RCLCPP_WARN(get_logger(), "cannot reach (%.2f, %.2f)", goal.x_m, goal.y_m);
      blacklist_.push_back(goal);
    } else if (code == rclcpp_action::ResultCode::SUCCEEDED) {
      if (reached_ && distance(*reached_, goal) <= same_goal_m) {
        blacklist_.push_back(goal);
      }
      reached_ = goal;
    }
  }

  Options options_;
  bool active_{};
  int ticks_{};
  std::optional<Point> goal_;
  /// Distinguishes the result of the current goal from those of replaced ones.
  std::uint64_t goal_id_{};
  std::optional<Point> reached_;
  std::vector<Point> blacklist_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_publisher_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp::Service<SetBool>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace r550_exploration

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<r550_exploration::ExplorationNode>());
  rclcpp::shutdown();
  return 0;
}
