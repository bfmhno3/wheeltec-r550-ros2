// Records routes in the map and drives them again with Nav2.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/follow_waypoints.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "r550_navigation/route_file.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace r550_navigation
{
namespace
{

using nav2_msgs::action::FollowPath;
using nav2_msgs::action::FollowWaypoints;
using nav2_msgs::action::NavigateToPose;
using std_srvs::srv::SetBool;
using std_srvs::srv::Trigger;

constexpr const char * map_frame = "map";
constexpr const char * base_frame = "base_footprint";
constexpr auto record_period = std::chrono::milliseconds(100);

geometry_msgs::msg::PoseStamped to_message(
  const Pose2d & pose, const std::string & frame_id, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::PoseStamped message;
  message.header.frame_id = frame_id;
  message.header.stamp = stamp;
  message.pose.position.x = pose.x_m;
  message.pose.position.y = pose.y_m;
  message.pose.orientation.z = std::sin(pose.yaw_rad / 2.0);
  message.pose.orientation.w = std::cos(pose.yaw_rad / 2.0);
  return message;
}

class RouteNode : public rclcpp::Node
{
public:
  RouteNode() : Node("route"), buffer_(get_clock()), listener_(buffer_)
  {
    file_ = declare_parameter("file", "", describe("Route file; the services fail while empty"));
    mode_ = declare_parameter(
      "mode", "path", describe("path: follow the recorded path; waypoints: navigate its poses"));
    loops_ = declare_parameter("loops", 0, describe("Extra repetitions of the route"));
    record_distance_m_ = declare_parameter(
      "record_distance_m", 0.05, describe("Distance in m between recorded poses"));
    record_angle_rad_ = declare_parameter(
      "record_angle_rad", 0.17, describe("Rotation in rad between recorded poses"));
    if (mode_ != "path" && mode_ != "waypoints") {
      throw std::invalid_argument("unknown mode " + mode_);
    }
    if (loops_ < 0) {
      throw std::invalid_argument("loops must not be negative");
    }

    navigate_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    follow_ = rclcpp_action::create_client<FollowPath>(this, "follow_path");
    waypoints_ = rclcpp_action::create_client<FollowWaypoints>(this, "follow_waypoints");

    record_service_ = create_service<SetBool>(
      "~/record", [this](
                    const SetBool::Request::SharedPtr & request,
                    const SetBool::Response::SharedPtr & response) {
        respond(*response, [&] { request->data ? start_recording() : stop_recording(); });
      });
    waypoint_service_ = create_service<Trigger>(
      "~/add_waypoint",
      [this](const Trigger::Request::SharedPtr &, const Trigger::Response::SharedPtr & response) {
        respond(*response, [this] { add_waypoint(); });
      });
    replay_service_ = create_service<SetBool>(
      "~/replay", [this](
                    const SetBool::Request::SharedPtr & request,
                    const SetBool::Response::SharedPtr & response) {
        respond(*response, [&] { request->data ? start_replay() : stop_replay(); });
      });
  }

private:
  static rcl_interfaces::msg::ParameterDescriptor describe(const std::string & text)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = text;
    descriptor.read_only = true;
    return descriptor;
  }

  /// Runs `action` and reports the exception it throws.
  template <typename Response, typename Action>
  void respond(Response & response, const Action & action)
  {
    try {
      if (file_.empty()) {
        throw std::runtime_error("parameter `file` is empty");
      }
      action();
      response.success = true;
    } catch (const std::exception & error) {
      response.success = false;
      response.message = error.what();
      RCLCPP_ERROR(get_logger(), "%s", error.what());
    }
  }

  Pose2d current_pose()
  {
    const auto transform =
      buffer_.lookupTransform(map_frame, base_frame, tf2::TimePointZero).transform;
    const auto & q = transform.rotation;
    return {
      .x_m = transform.translation.x,
      .y_m = transform.translation.y,
      .yaw_rad = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
  }

  void require_idle() const
  {
    if (replaying_) {
      throw std::runtime_error("a replay is running");
    }
    if (record_timer_) {
      throw std::runtime_error("a recording is running");
    }
  }

  void start_recording()
  {
    require_idle();
    recording_ = {};
    recording_.poses.push_back(current_pose());
    record_timer_ = create_wall_timer(record_period, [this] { record(); });
  }

  void record()
  {
    Pose2d pose;
    try {
      pose = current_pose();
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      return;
    }
    const Pose2d & last = recording_.poses.back();
    const double turned = std::remainder(pose.yaw_rad - last.yaw_rad, 2.0 * std::numbers::pi);
    if (
      std::hypot(pose.x_m - last.x_m, pose.y_m - last.y_m) >= record_distance_m_ ||
      std::abs(turned) >= record_angle_rad_) {
      recording_.poses.push_back(pose);
    }
  }

  void stop_recording()
  {
    if (!record_timer_) {
      throw std::runtime_error("no recording is running");
    }
    record_timer_.reset();
    save_route(file_, recording_);
    RCLCPP_INFO(get_logger(), "saved %zu poses to %s", recording_.poses.size(), file_.c_str());
  }

  void add_waypoint()
  {
    require_idle();
    const Route route = [this] {
      Route result = std::filesystem::exists(file_) ? load_route(file_) : Route{};
      if (result.frame_id != map_frame) {
        throw std::runtime_error("the route is not in the map frame");
      }
      result.poses.push_back(current_pose());
      return result;
    }();
    save_route(file_, route);
    RCLCPP_INFO(get_logger(), "waypoint %zu saved", route.poses.size());
  }

  void start_replay()
  {
    require_idle();
    route_ = load_route(file_);
    const bool ready = mode_ == "path"
                         ? navigate_->action_server_is_ready() && follow_->action_server_is_ready()
                         : waypoints_->action_server_is_ready();
    if (!ready) {
      throw std::runtime_error("navigation is not running");
    }
    replaying_ = true;
    ++replay_;
    remaining_loops_ = loops_;
    if (mode_ == "path") {
      go_to_start();
    } else {
      follow_waypoints();
    }
  }

  void stop_replay()
  {
    if (!replaying_) {
      return;
    }
    replaying_ = false;
    ++replay_;
    navigate_->async_cancel_all_goals();
    if (mode_ == "path") {
      follow_->async_cancel_all_goals();
    } else {
      waypoints_->async_cancel_all_goals();
    }
  }

  /// Sends a goal and calls `succeeded` with its result unless the replay has ended since.
  template <typename Action, typename Callback>
  void send(
    rclcpp_action::Client<Action> & client, const typename Action::Goal & goal, Callback succeeded)
  {
    typename rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback = [this, replay = replay_](const auto & handle) {
      if (!handle && replay == replay_) {
        fail("goal rejected");
      }
    };
    options.result_callback = [this, replay = replay_, succeeded](const auto & result) {
      if (replay != replay_) {
        return;
      }
      if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
        fail("goal failed: " + result.result->error_msg);
        return;
      }
      succeeded(*result.result);
    };
    client.async_send_goal(goal, options);
  }

  void fail(const std::string & reason)
  {
    RCLCPP_ERROR(get_logger(), "replay stopped, %s", reason.c_str());
    stop_replay();
  }

  void finish()
  {
    RCLCPP_INFO(get_logger(), "replay finished");
    replaying_ = false;
  }

  void go_to_start()
  {
    NavigateToPose::Goal goal;
    goal.pose = to_message(route_.poses.front(), route_.frame_id, now());
    send(*navigate_, goal, [this](const auto &) { follow_path(); });
  }

  void follow_path()
  {
    FollowPath::Goal goal;
    goal.path.header.frame_id = route_.frame_id;
    goal.path.header.stamp = now();
    for (const Pose2d & pose : route_.poses) {
      goal.path.poses.push_back(to_message(pose, route_.frame_id, now()));
    }
    goal.controller_id = "FollowPath";
    goal.goal_checker_id = "general_goal_checker";
    goal.progress_checker_id = "progress_checker";
    send(*follow_, goal, [this](const auto &) {
      if (remaining_loops_ > 0) {
        --remaining_loops_;
        go_to_start();
      } else {
        finish();
      }
    });
  }

  void follow_waypoints()
  {
    FollowWaypoints::Goal goal;
    for (const Pose2d & pose : route_.poses) {
      goal.poses.push_back(to_message(pose, route_.frame_id, now()));
    }
    goal.number_of_loops = static_cast<std::uint32_t>(loops_);
    send(*waypoints_, goal, [this](const FollowWaypoints::Result & result) {
      if (!result.missed_waypoints.empty()) {
        RCLCPP_WARN(get_logger(), "missed %zu waypoints", result.missed_waypoints.size());
      }
      finish();
    });
  }

  std::string file_;
  std::string mode_;
  std::int64_t loops_{};
  double record_distance_m_{};
  double record_angle_rad_{};

  Route recording_;
  Route route_;
  bool replaying_{};
  /// Distinguishes the callbacks of the current replay from those of a cancelled one.
  std::uint64_t replay_{};
  std::int64_t remaining_loops_{};

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr navigate_;
  rclcpp_action::Client<FollowPath>::SharedPtr follow_;
  rclcpp_action::Client<FollowWaypoints>::SharedPtr waypoints_;
  rclcpp::Service<SetBool>::SharedPtr record_service_;
  rclcpp::Service<Trigger>::SharedPtr waypoint_service_;
  rclcpp::Service<SetBool>::SharedPtr replay_service_;
  rclcpp::TimerBase::SharedPtr record_timer_;
};

}  // namespace
}  // namespace r550_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<r550_navigation::RouteNode>());
  rclcpp::shutdown();
  return 0;
}
