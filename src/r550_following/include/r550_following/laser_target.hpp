// Picks one object out of laser scans and keeps track of it.

#ifndef R550_FOLLOWING_LASER_TARGET_HPP_
#define R550_FOLLOWING_LASER_TARGET_HPP_

#include <optional>
#include <span>
#include <vector>

namespace r550_following
{

struct ScanView
{
  double angle_min_rad{};
  double angle_increment_rad{};
  std::span<const float> ranges;
};

/// Position in the frame of the scan.
struct Position
{
  double x_m{};
  double y_m{};
};

/// Centroids of the objects that are narrow enough to be followed, within `max_range_m`.
std::vector<Position> find_objects(const ScanView & scan, double max_range_m);

class TargetTracker
{
public:
  explicit TargetTracker(double gate_m) : gate_m_(gate_m) {}

  /// Returns the target among `objects`: at first the nearest one, then the one closest to where
  /// it was seen last. After a second without it, the nearest one again.
  std::optional<Position> update(const std::vector<Position> & objects, double time_s);

private:
  double gate_m_;
  std::optional<Position> last_;
  double last_time_s_{};
};

}  // namespace r550_following

#endif  // R550_FOLLOWING_LASER_TARGET_HPP_
