#include "r550_following/laser_target.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace r550_following
{
namespace
{

/// Neighbouring beams further apart than this belong to different objects.
constexpr double cluster_gap_m = 0.1;
constexpr double min_width_m = 0.03;
constexpr double max_width_m = 0.6;
constexpr std::size_t min_beams = 3;
constexpr double reacquire_after_s = 1.0;

using Cluster = std::vector<Position>;

double distance(const Position & a, const Position & b)
{
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
}

double range_of(const Position & position) { return std::hypot(position.x_m, position.y_m); }

std::vector<Cluster> split(const ScanView & scan)
{
  std::vector<Cluster> clusters;
  double previous = std::numeric_limits<double>::quiet_NaN();
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i];
    if (!std::isfinite(range)) {
      previous = range;
      continue;
    }
    // A comparison with a missing neighbour is false, so it starts a new cluster.
    if (!(std::abs(range - previous) <= cluster_gap_m)) {
      clusters.emplace_back();
    }
    const double angle = scan.angle_min_rad + static_cast<double>(i) * scan.angle_increment_rad;
    clusters.back().push_back({.x_m = range * std::cos(angle), .y_m = range * std::sin(angle)});
    previous = range;
  }

  // In a scan of a full turn, the last beam is next to the first.
  const bool full_turn = static_cast<double>(scan.ranges.size()) * scan.angle_increment_rad >
                         2.0 * std::numbers::pi - scan.angle_increment_rad / 2.0;
  if (
    full_turn && clusters.size() > 1 &&
    std::abs(static_cast<double>(scan.ranges.front()) - scan.ranges.back()) <= cluster_gap_m) {
    clusters.back().insert(clusters.back().end(), clusters.front().begin(), clusters.front().end());
    clusters.erase(clusters.begin());
  }
  return clusters;
}

}  // namespace

std::vector<Position> find_objects(const ScanView & scan, double max_range_m)
{
  std::vector<Position> objects;
  for (const Cluster & cluster : split(scan)) {
    const double width = distance(cluster.front(), cluster.back());
    if (cluster.size() < min_beams || width < min_width_m || width > max_width_m) {
      continue;
    }
    Position centroid;
    for (const Position & point : cluster) {
      centroid.x_m += point.x_m / static_cast<double>(cluster.size());
      centroid.y_m += point.y_m / static_cast<double>(cluster.size());
    }
    if (range_of(centroid) <= max_range_m) {
      objects.push_back(centroid);
    }
  }
  return objects;
}

std::optional<Position> TargetTracker::update(const std::vector<Position> & objects, double time_s)
{
  if (last_ && time_s - last_time_s_ > reacquire_after_s) {
    last_.reset();
  }
  const Position reference = last_.value_or(Position{});
  const auto closest = std::ranges::min_element(
    objects, {}, [&](const Position & object) { return distance(object, reference); });
  if (closest == objects.end() || (last_ && distance(*closest, reference) > gate_m_)) {
    return std::nullopt;
  }
  last_ = *closest;
  last_time_s_ = time_s;
  return last_;
}

}  // namespace r550_following
