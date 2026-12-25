#include "r550_assistant/tools.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <stdexcept>

#include "yaml-cpp/yaml.h"

namespace r550_assistant
{
namespace
{

using nlohmann::json;

constexpr double max_speed_m_s = 0.3;
constexpr double max_turn_rad_s = 1.0;
constexpr double max_duration_s = 5.0;

json function(
  const std::string & name, const std::string & description, const json & properties,
  const json & required = json::array())
{
  return {
    {"type", "function"},
    {"function",
     {{"name", name},
      {"description", description},
      {"parameters", {{"type", "object"}, {"properties", properties}, {"required", required}}}}}};
}

bool only_has(const json & arguments, std::initializer_list<const char *> names)
{
  return std::ranges::all_of(arguments.items(), [&](const auto & item) {
    return std::ranges::any_of(names, [&](const char * name) { return item.key() == name; });
  });
}

}  // namespace

Places load_places(const std::string & path)
{
  try {
    Places places;
    for (const auto & entry : YAML::LoadFile(path)) {
      const YAML::Node & pose = entry.second;
      if (!pose.IsSequence() || pose.size() != 3) {
        throw std::runtime_error("a place is name: [x, y, yaw]");
      }
      places[entry.first.as<std::string>()] = {
        .x_m = pose[0].as<double>(), .y_m = pose[1].as<double>(), .yaw_rad = pose[2].as<double>()};
    }
    return places;
  } catch (const std::runtime_error & error) {
    throw std::runtime_error("cannot load " + path + ": " + error.what());
  }
}

json tool_schemas(const Places & places)
{
  const json number{{"type", "number"}};
  json names = json::array();
  for (const auto & [name, place] : places) {
    names.push_back(name);
  }
  json tools = {
    function(
      "move",
      "Drive at a constant velocity. vx is forward and vy left in m/s (at most 0.3), wz turns "
      "left in rad/s (at most 1.0); duration_s is at most 5.",
      {{"vx", number}, {"vy", number}, {"wz", number}, {"duration_s", number}}, {"duration_s"}),
    function(
      "look", "Get the current camera image to answer a question about the surroundings.",
      {{"question", {{"type", "string"}}}}, {"question"}),
    function(
      "follow", "Follow the nearest object (laser) or an ArUco marker for up to a minute.",
      {{"target", {{"type", "string"}, {"enum", {"laser", "aruco"}}}}}, {"target"}),
    function("get_status", "Get battery, position and diagnostics.", json::object()),
    function("stop", "Stop all motion.", json::object()),
  };
  if (!places.empty()) {
    tools.push_back(function(
      "navigate_to", "Navigate to a known place, avoiding obstacles.",
      {{"place", {{"type", "string"}, {"enum", names}}}}, {"place"}));
  }
  return tools;
}

ToolCall parse_tool_call(
  const std::string & name, const std::string & arguments, const Places & places)
{
  // Some services send an empty string for no arguments.
  const json parsed = json::parse(arguments.empty() ? "{}" : arguments, nullptr, false);
  if (!parsed.is_object()) {
    return Refused{.reason = "the arguments are not a JSON object"};
  }
  Refused invalid{.reason = "invalid arguments for " + name};

  if (name == "move") {
    const bool numbers = std::ranges::all_of(parsed.items(), [](const auto & item) {
      return item.value().is_number() && std::isfinite(item.value().template get<double>());
    });
    if (
      !only_has(parsed, {"vx", "vy", "wz", "duration_s"}) || !numbers ||
      !parsed.contains("duration_s")) {
      return invalid;
    }
    const auto limited = [&parsed](const char * key, double limit) {
      return std::clamp(parsed.value(key, 0.0), -limit, limit);
    };
    return Move{
      .vx_m_s = limited("vx", max_speed_m_s),
      .vy_m_s = limited("vy", max_speed_m_s),
      .wz_rad_s = limited("wz", max_turn_rad_s),
      .duration_s = std::clamp(parsed.value("duration_s", 0.0), 0.0, max_duration_s)};
  }

  // The remaining tools take at most one string.
  const auto text = [&parsed](const char * key) -> std::string {
    if (!only_has(parsed, {key}) || !parsed.contains(key) || !parsed[key].is_string()) {
      return {};
    }
    return parsed[key].get<std::string>();
  };
  if (name == "navigate_to") {
    const auto place = places.find(text("place"));
    if (place == places.end()) {
      return Refused{.reason = "unknown place"};
    }
    return NavigateTo{.place = place->second};
  }
  if (name == "look") {
    const std::string question = text("question");
    return question.empty() ? ToolCall{invalid} : ToolCall{Look{.question = question}};
  }
  if (name == "follow") {
    const std::string target = text("target");
    if (target != "laser" && target != "aruco") {
      return invalid;
    }
    return Follow{.target = target};
  }
  if (name == "get_status" || name == "stop") {
    if (!parsed.empty()) {
      return invalid;
    }
    return name == "stop" ? ToolCall{Stop{}} : ToolCall{GetStatus{}};
  }
  return Refused{.reason = "unknown tool " + name};
}

}  // namespace r550_assistant
