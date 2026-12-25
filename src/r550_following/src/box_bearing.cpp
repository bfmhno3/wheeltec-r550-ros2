#include "r550_following/box_bearing.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include "opencv2/calib3d.hpp"

namespace r550_following
{

Bearings box_bearings(const cv::Rect & box, const CameraModel & camera)
{
  const double v = box.y + box.height / 2.0;
  const std::vector<cv::Point2d> pixels{
    {box.x + box.width * 0.75, v}, {box.x + box.width / 2.0, v}, {box.x + box.width * 0.25, v}};
  std::vector<cv::Point2d> rays;
  cv::undistortPoints(pixels, rays, camera.matrix, camera.distortion);
  const auto bearing = [&camera](const cv::Point2d & ray) {
    const cv::Vec3d direction = camera.rotation * cv::Vec3d(ray.x, ray.y, 1.0);
    return std::atan2(direction[1], direction[0]);
  };
  return {
    .right_rad = bearing(rays[0]), .centre_rad = bearing(rays[1]), .left_rad = bearing(rays[2])};
}

std::optional<double> median_range(const ScanView & scan, const Bearings & bearings)
{
  const double width =
    std::remainder(bearings.left_rad - bearings.right_rad, 2.0 * std::numbers::pi);
  std::vector<double> ranges;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double angle = scan.angle_min_rad + static_cast<double>(i) * scan.angle_increment_rad;
    const double from_right = std::remainder(angle - bearings.right_rad, 2.0 * std::numbers::pi);
    if (from_right >= 0.0 && from_right <= width && std::isfinite(scan.ranges[i])) {
      ranges.push_back(scan.ranges[i]);
    }
  }
  if (ranges.empty()) {
    return std::nullopt;
  }
  const auto middle = ranges.begin() + static_cast<long>(ranges.size() / 2);
  std::ranges::nth_element(ranges, middle);
  return *middle;
}

}  // namespace r550_following
