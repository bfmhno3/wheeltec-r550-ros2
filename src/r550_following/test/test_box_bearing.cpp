#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

#include "r550_following/box_bearing.hpp"

namespace
{

using r550_following::Bearings;
using r550_following::box_bearings;
using r550_following::CameraModel;
using r550_following::median_range;
using r550_following::ScanView;

// The optical frame has z forward, x right and y down; the scanner x forward, y left.
const CameraModel camera{
  .matrix = {500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0},
  .distortion = {0.0, 0.0, 0.0, 0.0, 0.0},
  .rotation = {0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0}};

TEST(BoxBearing, PointsAheadForACentredBox)
{
  const Bearings bearings = box_bearings({270, 200, 100, 80}, camera);
  EXPECT_NEAR(bearings.centre_rad, 0.0, 1e-9);
  EXPECT_NEAR(bearings.left_rad, std::atan(25.0 / 500.0), 1e-9);
  EXPECT_NEAR(bearings.right_rad, -std::atan(25.0 / 500.0), 1e-9);
}

TEST(BoxBearing, IsNegativeOnTheRightOfTheImage)
{
  const Bearings bearings = box_bearings({520, 200, 100, 80}, camera);
  EXPECT_NEAR(bearings.centre_rad, -std::atan(250.0 / 500.0), 1e-9);
  EXPECT_LT(bearings.right_rad, bearings.centre_rad);
  EXPECT_GT(bearings.left_rad, bearings.centre_rad);
}

TEST(BoxBearing, TakesTheMedianOfTheRangesInside)
{
  const double increment = 0.01;
  std::vector<float> ranges(629, 5.0F);
  // Beam 314 points ahead.
  ranges[313] = 1.0F;
  ranges[314] = 1.1F;
  ranges[315] = std::numeric_limits<float>::infinity();
  const ScanView scan{.angle_min_rad = -3.14, .angle_increment_rad = increment, .ranges = ranges};
  const Bearings narrow{.right_rad = -0.015, .centre_rad = 0.0, .left_rad = 0.015};
  EXPECT_FLOAT_EQ(median_range(scan, narrow).value_or(0.0), 1.1F);

  ranges[313] = ranges[314] = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(median_range(scan, narrow));
}

TEST(BoxBearing, HandlesBearingsAcrossTheBack)
{
  std::vector<float> ranges(628, 5.0F);
  ranges[0] = ranges[627] = 2.0F;
  ranges[1] = 2.0F;
  const ScanView scan{
    .angle_min_rad = -std::numbers::pi, .angle_increment_rad = 0.01, .ranges = ranges};
  const Bearings behind{.right_rad = 3.13, .centre_rad = std::numbers::pi, .left_rad = -3.13};
  EXPECT_FLOAT_EQ(median_range(scan, behind).value_or(0.0), 2.0F);
}

}  // namespace
