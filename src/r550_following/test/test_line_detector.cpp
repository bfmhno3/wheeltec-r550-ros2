#include <gtest/gtest.h>

#include "opencv2/imgproc.hpp"
#include "r550_following/line_detector.hpp"

namespace
{

using r550_following::line_offset;
using r550_following::LineColor;

const cv::Scalar red(20, 20, 200);
/// Hue 175, on the other side of the wrap.
const cv::Scalar pinkish_red(56, 20, 200);

/// A grey floor with a vertical stripe at `x`.
cv::Mat floor_with_line(int x, const cv::Scalar & color)
{
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(128, 128, 128));
  cv::rectangle(image, cv::Point(x - 15, 0), cv::Point(x + 15, 479), color, cv::FILLED);
  return image;
}

TEST(LineDetector, LocatesTheLine)
{
  EXPECT_NEAR(line_offset(floor_with_line(320, red), LineColor::kRed).value_or(9.0), 0.0, 0.01);
  EXPECT_NEAR(line_offset(floor_with_line(160, red), LineColor::kRed).value_or(9.0), -0.5, 0.01);
  EXPECT_NEAR(line_offset(floor_with_line(480, red), LineColor::kRed).value_or(9.0), 0.5, 0.01);
}

TEST(LineDetector, FindsRedOnBothSidesOfTheHueWrap)
{
  EXPECT_TRUE(line_offset(floor_with_line(320, pinkish_red), LineColor::kRed));
}

TEST(LineDetector, ReportsAnAbsentLine)
{
  EXPECT_FALSE(line_offset(floor_with_line(320, red), LineColor::kBlue));
  // Only in the upper part of the image.
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(128, 128, 128));
  cv::rectangle(image, cv::Point(300, 0), cv::Point(340, 300), red, cv::FILLED);
  EXPECT_FALSE(line_offset(image, LineColor::kRed));
  // Specks are not a line.
  cv::rectangle(image, cv::Point(100, 400), cv::Point(102, 402), red, cv::FILLED);
  EXPECT_FALSE(line_offset(image, LineColor::kRed));
}

TEST(LineDetector, KnowsTheColorNames)
{
  EXPECT_EQ(r550_following::line_color("black"), LineColor::kBlack);
  EXPECT_FALSE(r550_following::line_color("purple"));
}

}  // namespace
