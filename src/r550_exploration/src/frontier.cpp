#include "r550_exploration/frontier.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <utility>

namespace r550_exploration
{
namespace
{

constexpr std::int8_t unknown = -1;
/// Occupancy values up to this count as free.
constexpr std::int8_t max_free = 25;
/// The robot may stand on a cell that is not free; the search starts this close to it.
constexpr double start_radius_m = 0.3;
constexpr int unreached = -1;

struct Cell
{
  Cell(long column, long row) : x(column), y(row) {}

  long x;
  long y;
};

class Map
{
public:
  explicit Map(const Grid & grid) : grid_(grid) {}

  [[nodiscard]] bool contains(const Cell & cell) const
  {
    return cell.x >= 0 && cell.y >= 0 && std::cmp_less(cell.x, grid_.width) &&
           std::cmp_less(cell.y, grid_.height);
  }

  [[nodiscard]] std::size_t index(const Cell & cell) const
  {
    return static_cast<std::size_t>(cell.y) * grid_.width + static_cast<std::size_t>(cell.x);
  }

  [[nodiscard]] bool free(const Cell & cell) const
  {
    if (!contains(cell)) {
      return false;
    }
    const std::int8_t value = grid_.cells[index(cell)];
    return value >= 0 && value <= max_free;
  }

  [[nodiscard]] Point center(const Cell & cell) const
  {
    return {
      .x_m = grid_.origin_x_m + (static_cast<double>(cell.x) + 0.5) * grid_.resolution_m,
      .y_m = grid_.origin_y_m + (static_cast<double>(cell.y) + 0.5) * grid_.resolution_m};
  }

  [[nodiscard]] bool borders_unknown(const Cell & cell) const
  {
    const std::array<Cell, 4> neighbours{
      {{cell.x + 1, cell.y}, {cell.x - 1, cell.y}, {cell.x, cell.y + 1}, {cell.x, cell.y - 1}}};
    return std::ranges::any_of(neighbours, [this](const Cell & neighbour) {
      return contains(neighbour) && grid_.cells[index(neighbour)] == unknown;
    });
  }

  [[nodiscard]] std::optional<Cell> nearest_free(const Point & point) const
  {
    const Cell at{
      static_cast<long>(std::floor((point.x_m - grid_.origin_x_m) / grid_.resolution_m)),
      static_cast<long>(std::floor((point.y_m - grid_.origin_y_m) / grid_.resolution_m))};
    const auto reach = static_cast<long>(std::ceil(start_radius_m / grid_.resolution_m));
    std::optional<Cell> best;
    double best_distance = start_radius_m;
    for (long dy = -reach; dy <= reach; ++dy) {
      for (long dx = -reach; dx <= reach; ++dx) {
        const Cell cell{at.x + dx, at.y + dy};
        if (!free(cell)) {
          continue;
        }
        const Point middle = center(cell);
        const double distance = std::hypot(middle.x_m - point.x_m, middle.y_m - point.y_m);
        if (distance <= best_distance) {
          best = cell;
          best_distance = distance;
        }
      }
    }
    return best;
  }

private:
  const Grid & grid_;
};

}  // namespace

std::optional<std::vector<Frontier>> find_frontiers(
  const Grid & grid, const Point & robot, const Options & options, std::span<const Point> blacklist)
{
  const Map map(grid);
  if (grid.resolution_m <= 0.0 || grid.cells.size() != grid.width * grid.height) {
    return std::nullopt;
  }
  const auto start = map.nearest_free(robot);
  if (!start) {
    return std::nullopt;
  }

  // Breadth-first search over the free cells, in steps from the start.
  std::vector<int> steps(grid.cells.size(), unreached);
  std::vector<bool> on_frontier(grid.cells.size(), false);
  std::vector<Cell> frontier_cells;
  std::deque<Cell> queue{*start};
  steps[map.index(*start)] = 0;
  while (!queue.empty()) {
    const Cell cell = queue.front();
    queue.pop_front();
    if (map.borders_unknown(cell)) {
      on_frontier[map.index(cell)] = true;
      frontier_cells.push_back(cell);
    }
    for (const Cell & next :
         {Cell{cell.x + 1, cell.y}, Cell{cell.x - 1, cell.y}, Cell{cell.x, cell.y + 1},
          Cell{cell.x, cell.y - 1}}) {
      if (map.free(next) && steps[map.index(next)] == unreached) {
        steps[map.index(next)] = steps[map.index(cell)] + 1;
        queue.push_back(next);
      }
    }
  }

  std::vector<Frontier> frontiers;
  for (const Cell & seed : frontier_cells) {
    if (!on_frontier[map.index(seed)]) {
      continue;
    }
    // Collect the 8-connected cluster, removing its cells from the set.
    std::vector<Cell> cluster{seed};
    on_frontier[map.index(seed)] = false;
    for (std::size_t i = 0; i < cluster.size(); ++i) {
      const Cell cell = cluster[i];
      for (long dy = -1; dy <= 1; ++dy) {
        for (long dx = -1; dx <= 1; ++dx) {
          const Cell next{cell.x + dx, cell.y + dy};
          if (map.contains(next) && on_frontier[map.index(next)]) {
            on_frontier[map.index(next)] = false;
            cluster.push_back(next);
          }
        }
      }
    }

    const double size_m = static_cast<double>(cluster.size()) * grid.resolution_m;
    if (size_m < options.min_frontier_m) {
      continue;
    }
    Point centroid;
    for (const Cell & cell : cluster) {
      const Point point = map.center(cell);
      centroid.x_m += point.x_m / static_cast<double>(cluster.size());
      centroid.y_m += point.y_m / static_cast<double>(cluster.size());
    }
    // The centroid itself may be unknown or occupied.
    const auto distance_to_centroid = [&](const Cell & cell) {
      const Point point = map.center(cell);
      return std::hypot(point.x_m - centroid.x_m, point.y_m - centroid.y_m);
    };
    const Cell goal_cell = *std::ranges::min_element(cluster, {}, distance_to_centroid);
    const Point goal = map.center(goal_cell);
    const bool listed = std::ranges::any_of(blacklist, [&](const Point & point) {
      return std::hypot(point.x_m - goal.x_m, point.y_m - goal.y_m) <= options.blacklist_radius_m;
    });
    if (!listed) {
      frontiers.push_back(
        {.goal = goal,
         .size_m = size_m,
         .distance_m = steps[map.index(goal_cell)] * grid.resolution_m});
    }
  }

  std::ranges::sort(frontiers, {}, [&](const Frontier & frontier) {
    return frontier.distance_m - options.gain_weight * frontier.size_m;
  });
  return frontiers;
}

}  // namespace r550_exploration
