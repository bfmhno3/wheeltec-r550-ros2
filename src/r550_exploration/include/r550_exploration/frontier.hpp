// Finds the borders between the explored and the unknown part of an occupancy grid.

#ifndef R550_EXPLORATION_FRONTIER_HPP_
#define R550_EXPLORATION_FRONTIER_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace r550_exploration
{

/// An occupancy grid as in nav_msgs/OccupancyGrid, without rotation of its origin.
struct Grid
{
  std::size_t width{};
  std::size_t height{};
  double resolution_m{};
  double origin_x_m{};
  double origin_y_m{};
  std::span<const std::int8_t> cells;
};

struct Point
{
  double x_m{};
  double y_m{};
};

struct Frontier
{
  /// The cell of the frontier closest to its centroid.
  Point goal;
  double size_m{};
  /// Length of the way from the robot to `goal` through free cells.
  double distance_m{};
};

struct Options
{
  /// Shorter frontiers are ignored.
  double min_frontier_m{0.3};
  /// Metres of detour that one metre of frontier is worth.
  double gain_weight{0.5};
  /// Frontiers with their goal this close to a blacklisted point are ignored.
  double blacklist_radius_m{0.3};
};

/// Returns the frontiers reachable from `robot`, best first, or nothing when there is no free cell
/// near the robot to search from.
std::optional<std::vector<Frontier>> find_frontiers(
  const Grid & grid, const Point & robot, const Options & options,
  std::span<const Point> blacklist = {});

}  // namespace r550_exploration

#endif  // R550_EXPLORATION_FRONTIER_HPP_
