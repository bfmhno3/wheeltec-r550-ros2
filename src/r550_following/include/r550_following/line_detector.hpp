// Finds a coloured line on the floor in a camera image.

#ifndef R550_FOLLOWING_LINE_DETECTOR_HPP_
#define R550_FOLLOWING_LINE_DETECTOR_HPP_

#include <cstdint>
#include <optional>
#include <string_view>

#include "opencv2/core.hpp"

namespace r550_following
{

enum class LineColor : std::uint8_t
{
  kRed,
  kGreen,
  kBlue,
  kYellow,
  kBlack
};

/// Returns nothing for a name other than red, green, blue, yellow or black.
std::optional<LineColor> line_color(std::string_view name);

/// Horizontal position of the line in the lower quarter of a BGR image, from -1 at the left edge
/// to 1 at the right edge, or nothing without a line.
std::optional<double> line_offset(const cv::Mat & image, LineColor color);

}  // namespace r550_following

#endif  // R550_FOLLOWING_LINE_DETECTOR_HPP_
