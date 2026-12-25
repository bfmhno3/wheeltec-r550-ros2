// Turns the box around a tracked object in the image into a position, using the laser scan.

#ifndef R550_FOLLOWING_BOX_BEARING_HPP_
#define R550_FOLLOWING_BOX_BEARING_HPP_

#include <optional>

#include "opencv2/core.hpp"
#include "r550_following/laser_target.hpp"

namespace r550_following
{

/// Directions in the scanner's horizontal plane, counter-clockwise from its x axis.
struct Bearings
{
  double right_rad{};
  double centre_rad{};
  double left_rad{};
};

struct CameraModel
{
  cv::Matx33d matrix;
  std::vector<double> distortion;
  /// Rotation from the optical frame to the frame of the scanner.
  cv::Matx33d rotation;
};

/// Bearings of the centre of `box` and of the points a quarter of its width to either side.
Bearings box_bearings(const cv::Rect & box, const CameraModel & camera);

/// Median of the finite ranges between the outer bearings, or nothing if there is none.
std::optional<double> median_range(const ScanView & scan, const Bearings & bearings);

}  // namespace r550_following

#endif  // R550_FOLLOWING_BOX_BEARING_HPP_
