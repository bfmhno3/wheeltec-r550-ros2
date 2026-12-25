#include "r550_following/line_detector.hpp"

#include "opencv2/imgproc.hpp"

namespace r550_following
{
namespace
{

/// Smallest share of the searched area that counts as a line.
constexpr double min_area = 0.002;

cv::Mat threshold(const cv::Mat & hsv, LineColor color)
{
  cv::Mat mask;
  switch (color) {
    case LineColor::kRed: {
      // Red lies on both sides of the wrap of the hue.
      cv::Mat upper;
      cv::inRange(hsv, cv::Scalar(0, 70, 50), cv::Scalar(10, 255, 255), mask);
      cv::inRange(hsv, cv::Scalar(170, 70, 50), cv::Scalar(180, 255, 255), upper);
      cv::bitwise_or(mask, upper, mask);
      break;
    }
    case LineColor::kGreen:
      cv::inRange(hsv, cv::Scalar(40, 70, 50), cv::Scalar(80, 255, 255), mask);
      break;
    case LineColor::kBlue:
      cv::inRange(hsv, cv::Scalar(100, 70, 50), cv::Scalar(125, 255, 255), mask);
      break;
    case LineColor::kYellow:
      cv::inRange(hsv, cv::Scalar(20, 70, 50), cv::Scalar(35, 255, 255), mask);
      break;
    case LineColor::kBlack:
      cv::inRange(hsv, cv::Scalar(0, 0, 0), cv::Scalar(180, 255, 40), mask);
      break;
  }
  return mask;
}

}  // namespace

std::optional<LineColor> line_color(std::string_view name)
{
  if (name == "red") {
    return LineColor::kRed;
  }
  if (name == "green") {
    return LineColor::kGreen;
  }
  if (name == "blue") {
    return LineColor::kBlue;
  }
  if (name == "yellow") {
    return LineColor::kYellow;
  }
  if (name == "black") {
    return LineColor::kBlack;
  }
  return std::nullopt;
}

std::optional<double> line_offset(const cv::Mat & image, LineColor color)
{
  const int height = image.rows / 4;
  cv::Mat hsv;
  cv::cvtColor(image(cv::Rect(0, image.rows - height, image.cols, height)), hsv, cv::COLOR_BGR2HSV);
  cv::Mat mask = threshold(hsv, color);
  cv::morphologyEx(
    mask, mask, cv::MORPH_OPEN, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5)));

  const cv::Moments moments = cv::moments(mask, true);
  if (moments.m00 <= min_area * static_cast<double>(mask.total())) {
    return std::nullopt;
  }
  const double half = (image.cols - 1) / 2.0;
  return (moments.m10 / moments.m00 - half) / half;
}

}  // namespace r550_following
