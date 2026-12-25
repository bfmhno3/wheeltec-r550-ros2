// Turns text requests into tool calls of a language model and runs the allowed ones.

#include <curl/curl.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stop_token>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_msgs/action/follow_object.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "r550_assistant/chat_client.hpp"
#include "r550_assistant/tools.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace r550_assistant
{
namespace
{

using namespace std::chrono_literals;
using nav2_msgs::action::FollowObject;
using nav2_msgs::action::NavigateToPose;
using nlohmann::json;
using SteadyClock = std::chrono::steady_clock;

constexpr int max_tool_rounds = 8;
constexpr std::size_t max_turns = 10;
constexpr double max_image_age_s = 2.0;
constexpr auto move_period = 100ms;
constexpr auto poll_period = 20ms;
constexpr auto goal_response_timeout = 5s;
constexpr auto follow_duration = 60s;

constexpr const char * system_prompt =
  "You control a small three-wheeled omnidirectional robot: x is forward, y is left. "
  "Act only through the tools, and answer briefly in the language of the user.";

std::string base64(const std::vector<std::uint8_t> & data)
{
  static constexpr const char * alphabet =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string text;
  text.reserve((data.size() + 2) / 3 * 4);
  for (std::size_t i = 0; i < data.size(); i += 3) {
    const std::size_t left = data.size() - i;
    const std::uint32_t block = static_cast<std::uint32_t>(data[i]) << 16 |
                                (left > 1 ? data[i + 1] << 8 : 0) | (left > 2 ? data[i + 2] : 0);
    text += alphabet[block >> 18];
    text += alphabet[(block >> 12) & 63];
    text += left > 1 ? alphabet[(block >> 6) & 63] : '=';
    text += left > 2 ? alphabet[block & 63] : '=';
  }
  return text;
}

class AssistantNode : public rclcpp::Node
{
public:
  AssistantNode() : Node("assistant")
  {
    service_.base_url = declare_parameter(
      "base_url", "https://dashscope.aliyuncs.com/compatible-mode/v1",
      describe("OpenAI-compatible API"));
    model_ = declare_parameter("model", "qwen3-vl-plus", describe("Model with vision and tools"));
    const std::string places_file = declare_parameter(
      "places_file", "", describe("YAML file of name: [x, y, yaw] places in the map"));
    if (!places_file.empty()) {
      places_ = load_places(places_file);
    }
    // Read before any other thread exists.
    if (const char * key = std::getenv("R550_LLM_API_KEY")) {  // NOLINT(concurrency-mt-unsafe)
      service_.api_key = key;
    }

    velocity_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel/app", 10);
    response_publisher_ = create_publisher<std_msgs::msg::String>("~/response", 10);
    request_subscription_ = create_subscription<std_msgs::msg::String>(
      "~/request", 10, [this](const std_msgs::msg::String & message) { on_request(message.data); });
    cancel_service_ = create_service<std_srvs::srv::Trigger>(
      "~/cancel", [this](
                    const std_srvs::srv::Trigger::Request::SharedPtr &,
                    const std_srvs::srv::Trigger::Response::SharedPtr & response) {
        cancel();
        response->success = true;
      });

    image_subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "camera/image_raw/compressed", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::CompressedImage::ConstSharedPtr & image) {
        const std::scoped_lock lock(mutex_);
        image_ = image;
        image_time_ = SteadyClock::now();
      });
    battery_subscription_ = create_subscription<sensor_msgs::msg::BatteryState>(
      "battery_state", 1, [this](const sensor_msgs::msg::BatteryState & battery) {
        const std::scoped_lock lock(mutex_);
        status_["battery_v"] = battery.voltage;
      });
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", 1, [this](const nav_msgs::msg::Odometry & odometry) {
        const auto & pose = odometry.pose.pose;
        const std::scoped_lock lock(mutex_);
        status_["odometry"] = {
          {"x_m", pose.position.x},
          {"y_m", pose.position.y},
          {"yaw_rad", 2.0 * std::atan2(pose.orientation.z, pose.orientation.w)}};
      });
    diagnostics_subscription_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10, [this](const diagnostic_msgs::msg::DiagnosticArray & array) {
        const std::scoped_lock lock(mutex_);
        for (const auto & entry : array.status) {
          status_["diagnostics"][entry.name] = entry.message;
        }
      });

    navigate_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    follow_ = rclcpp_action::create_client<FollowObject>(this, "follow_object");
  }

private:
  static rcl_interfaces::msg::ParameterDescriptor describe(const std::string & text)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = text;
    descriptor.read_only = true;
    return descriptor;
  }

  void respond(const std::string & text)
  {
    std_msgs::msg::String message;
    message.data = text;
    response_publisher_->publish(message);
  }

  void on_request(const std::string & text)
  {
    if (busy_) {
      respond("busy: cancel the current request first");
      return;
    }
    if (service_.api_key.empty()) {
      respond("error: the environment variable R550_LLM_API_KEY is not set");
      return;
    }
    busy_ = true;
    // Assigning joins the previous thread, which has finished.
    worker_ = std::jthread([this, text](const std::stop_token & stop) {
      try {
        converse(text, stop);
      } catch (const std::exception & error) {
        // For example a reply of the model with unexpected types.
        respond(std::string("error: ") + error.what());
      }
      busy_ = false;
    });
  }

  void cancel()
  {
    worker_.request_stop();
    drive({});
    const std::scoped_lock lock(mutex_);
    history_.clear();
  }

  void converse(const std::string & text, const std::stop_token & stop)
  {
    std::vector<json> turn{{{"role", "user"}, {"content", text}}};
    for (int round = 0; round <= max_tool_rounds; ++round) {
      json messages = json::array({{{"role", "system"}, {"content", system_prompt}}});
      {
        const std::scoped_lock lock(mutex_);
        for (const auto & earlier : history_) {
          for (const auto & message : earlier) {
            messages.push_back(message);
          }
        }
      }
      for (const auto & message : turn) {
        messages.push_back(message);
      }

      const ChatReply reply = complete(
        service_, {{"model", model_}, {"messages", messages}, {"tools", tool_schemas(places_)}},
        stop);
      if (stop.stop_requested()) {
        respond("cancelled");
        return;
      }
      if (!reply.message) {
        respond("error: " + reply.error);
        return;
      }
      turn.push_back(*reply.message);
      const json calls = reply.message->value("tool_calls", json::array());
      if (!calls.is_array() || calls.empty()) {
        const json content = reply.message->value("content", json());
        remember(std::move(turn), stop);
        respond(content.is_string() ? content.get<std::string>() : "");
        return;
      }
      if (round == max_tool_rounds) {
        break;
      }

      std::vector<json> images;
      for (const auto & call : calls) {
        const auto & function = call.at("function");
        const std::string result = run(
          parse_tool_call(function.value("name", ""), function.value("arguments", ""), places_),
          images, stop);
        turn.push_back(
          {{"role", "tool"}, {"tool_call_id", call.value("id", "")}, {"content", result}});
        if (stop.stop_requested()) {
          respond("cancelled");
          return;
        }
      }
      turn.insert(turn.end(), images.begin(), images.end());
    }
    respond("error: too many tool calls");
  }

  void remember(std::vector<json> turn, const std::stop_token & stop)
  {
    // Images are large and outdated by the next request.
    for (auto & message : turn) {
      if (message.value("role", "") == "user" && message["content"].is_array()) {
        message["content"] = "(a camera image)";
      }
    }
    const std::scoped_lock lock(mutex_);
    if (stop.stop_requested()) {
      return;
    }
    history_.push_back(std::move(turn));
    if (history_.size() > max_turns) {
      history_.pop_front();
    }
  }

  /// Runs one call and returns its result for the model.
  std::string run(const ToolCall & call, std::vector<json> & images, const std::stop_token & stop)
  {
    if (const auto * refused = std::get_if<Refused>(&call)) {
      return "error: " + refused->reason;
    }
    if (const auto * motion = std::get_if<Move>(&call)) {
      return move(*motion, stop);
    }
    if (const auto * goal = std::get_if<NavigateTo>(&call)) {
      return navigate(goal->place, stop);
    }
    if (const auto * question = std::get_if<Look>(&call)) {
      return look(question->question, images);
    }
    if (const auto * target = std::get_if<Follow>(&call)) {
      return follow(target->target, stop);
    }
    if (std::holds_alternative<GetStatus>(call)) {
      const std::scoped_lock lock(mutex_);
      return status_.dump();
    }
    drive({});
    navigate_->async_cancel_all_goals();
    follow_->async_cancel_all_goals();
    return "stopped";
  }

  void drive(const Move & motion)
  {
    geometry_msgs::msg::TwistStamped command;
    command.header.stamp = now();
    command.header.frame_id = "base_footprint";
    command.twist.linear.x = motion.vx_m_s;
    command.twist.linear.y = motion.vy_m_s;
    command.twist.angular.z = motion.wz_rad_s;
    velocity_publisher_->publish(command);
  }

  std::string move(const Move & motion, const std::stop_token & stop)
  {
    const auto end = SteadyClock::now() + std::chrono::duration<double>(motion.duration_s);
    auto next = SteadyClock::now();
    while (SteadyClock::now() < end && !stop.stop_requested()) {
      if (SteadyClock::now() >= next) {
        drive(motion);
        next += move_period;
      }
      std::this_thread::sleep_for(poll_period);
    }
    drive({});
    return "done";
  }

  template <typename Future>
  static bool wait(
    const Future & future, SteadyClock::time_point deadline, const std::stop_token & stop)
  {
    while (future.wait_for(poll_period) != std::future_status::ready) {
      if (stop.stop_requested() || SteadyClock::now() > deadline) {
        return false;
      }
    }
    return true;
  }

  /// Sends a goal and waits for its end, cancelling it on a stop request or after `limit`.
  template <typename Action>
  std::string act(
    rclcpp_action::Client<Action> & client, const typename Action::Goal & goal,
    SteadyClock::duration limit, const std::stop_token & stop)
  {
    if (!client.action_server_is_ready()) {
      return "error: the server for this is not running";
    }
    auto sent = client.async_send_goal(goal);
    // Not interrupted by a stop request: the handle is needed to cancel the goal.
    if (!wait(sent, SteadyClock::now() + goal_response_timeout, {}) || !sent.get()) {
      return "error: the goal was not accepted";
    }
    const auto & handle = sent.get();
    const auto result = client.async_get_result(handle);
    const auto deadline = limit == SteadyClock::duration::max() ? SteadyClock::time_point::max()
                                                                : SteadyClock::now() + limit;
    if (!wait(result, deadline, stop)) {
      client.async_cancel_goal(handle);
      return stop.stop_requested() ? "cancelled" : "stopped after the time limit";
    }
    const auto & wrapped = result.get();
    return wrapped.code == rclcpp_action::ResultCode::SUCCEEDED
             ? "done"
             : "error: " + wrapped.result->error_msg;
  }

  std::string navigate(const Place & place, const std::stop_token & stop)
  {
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = place.x_m;
    goal.pose.pose.position.y = place.y_m;
    goal.pose.pose.orientation.z = std::sin(place.yaw_rad / 2.0);
    goal.pose.pose.orientation.w = std::cos(place.yaw_rad / 2.0);
    return act(*navigate_, goal, SteadyClock::duration::max(), stop);
  }

  std::string follow(const std::string & target, const std::stop_token & stop)
  {
    FollowObject::Goal goal;
    goal.pose_topic = "follow/" + target + "/pose";
    goal.max_duration = rclcpp::Duration(follow_duration);
    // The server ends the goal itself; the margin only guards against a hung one.
    return act(*follow_, goal, follow_duration + goal_response_timeout, stop);
  }

  std::string look(const std::string & question, std::vector<json> & images)
  {
    sensor_msgs::msg::CompressedImage::ConstSharedPtr image;
    {
      const std::scoped_lock lock(mutex_);
      const std::chrono::duration<double> age = SteadyClock::now() - image_time_;
      if (image_ && age.count() <= max_image_age_s) {
        image = image_;
      }
    }
    if (!image) {
      return "error: there is no current camera image";
    }
    const std::string type = image->format.find("png") != std::string::npos ? "png" : "jpeg";
    images.push_back(
      {{"role", "user"},
       {"content",
        {{{"type", "text"}, {"text", question}},
         {{"type", "image_url"},
          {"image_url", {{"url", "data:image/" + type + ";base64," + base64(image->data)}}}}}}});
    return "the image follows";
  }

  Service service_;
  std::string model_;
  Places places_;

  std::mutex mutex_;
  std::deque<std::vector<json>> history_;
  json status_ = json::object();
  sensor_msgs::msg::CompressedImage::ConstSharedPtr image_;
  SteadyClock::time_point image_time_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr response_publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr request_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr navigate_;
  rclcpp_action::Client<FollowObject>::SharedPtr follow_;
  std::atomic<bool> busy_{false};
  /// Last member: stopped and joined before anything it uses is destroyed.
  std::jthread worker_;
};

}  // namespace
}  // namespace r550_assistant

int main(int argc, char ** argv)
{
  curl_global_init(CURL_GLOBAL_DEFAULT);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<r550_assistant::AssistantNode>());
  rclcpp::shutdown();
  curl_global_cleanup();
  return 0;
}
