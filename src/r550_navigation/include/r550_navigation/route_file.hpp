// Reading and writing recorded routes.

#ifndef R550_NAVIGATION_ROUTE_FILE_HPP_
#define R550_NAVIGATION_ROUTE_FILE_HPP_

#include <string>
#include <vector>

namespace r550_navigation
{

struct Pose2d
{
  double x_m{};
  double y_m{};
  double yaw_rad{};
};

/// The file holds `frame_id: map` and `poses: [[x, y, yaw], ...]`.
struct Route
{
  std::string frame_id{"map"};
  std::vector<Pose2d> poses;
};

/// Throws std::runtime_error when the file cannot be read, is malformed or has no pose.
Route load_route(const std::string & path);

/// Replaces the file in one step. Throws std::runtime_error on failure.
void save_route(const std::string & path, const Route & route);

}  // namespace r550_navigation

#endif  // R550_NAVIGATION_ROUTE_FILE_HPP_
