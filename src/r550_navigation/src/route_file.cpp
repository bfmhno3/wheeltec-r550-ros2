#include "r550_navigation/route_file.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <system_error>

#include "yaml-cpp/yaml.h"

namespace r550_navigation
{

Route load_route(const std::string & path)
{
  try {
    const YAML::Node file = YAML::LoadFile(path);
    Route route;
    route.frame_id = file["frame_id"].as<std::string>();
    for (const auto & entry : file["poses"]) {
      if (!entry.IsSequence() || entry.size() != 3) {
        throw std::runtime_error("a pose is [x, y, yaw]");
      }
      const Pose2d pose{
        .x_m = entry[0].as<double>(),
        .y_m = entry[1].as<double>(),
        .yaw_rad = entry[2].as<double>()};
      if (!std::isfinite(pose.x_m) || !std::isfinite(pose.y_m) || !std::isfinite(pose.yaw_rad)) {
        throw std::runtime_error("a pose is not finite");
      }
      route.poses.push_back(pose);
    }
    if (route.poses.empty()) {
      throw std::runtime_error("no poses");
    }
    return route;
  } catch (const std::runtime_error & error) {
    // YAML exceptions derive from std::runtime_error.
    throw std::runtime_error("cannot load " + path + ": " + error.what());
  }
}

void save_route(const std::string & path, const Route & route)
{
  YAML::Emitter out;
  out << YAML::BeginMap << YAML::Key << "frame_id" << YAML::Value << route.frame_id;
  out << YAML::Key << "poses" << YAML::Value << YAML::BeginSeq;
  for (const Pose2d & pose : route.poses) {
    out << YAML::Flow << YAML::BeginSeq << pose.x_m << pose.y_m << pose.yaw_rad << YAML::EndSeq;
  }
  out << YAML::EndSeq << YAML::EndMap;

  const std::string temporary = path + ".tmp";
  std::ofstream file(temporary, std::ios::trunc);
  file << out.c_str() << '\n';
  file.close();
  if (!file) {
    throw std::runtime_error("cannot write " + temporary);
  }
  std::error_code error;
  std::filesystem::rename(temporary, path, error);
  if (error) {
    throw std::runtime_error("cannot write " + path + ": " + error.message());
  }
}

}  // namespace r550_navigation
