#include "r550_lidar/n10.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace r550_lidar
{
namespace
{

constexpr std::array<std::uint8_t, 3> header{0xA5, 0x5A, 0x3A};
constexpr std::size_t start_angle_at = 5;
constexpr std::size_t points_at = 7;
constexpr std::size_t point_size = 3;
constexpr std::size_t end_angle_at = points_at + points_per_packet * point_size;
/// A packet covers a few degrees; anything wider is corrupt.
constexpr double max_span_deg = 90.0;
constexpr std::size_t min_points_per_revolution = scan_bins / 2;
constexpr std::uint16_t no_return = 0xFFFF;

}  // namespace

bool N10Decoder::header_matches() const
{
  return std::equal(
    buffer_.begin(), buffer_.begin() + static_cast<long>(std::min(size_, header.size())),
    header.begin());
}

void N10Decoder::drop_first()
{
  std::copy(buffer_.begin() + 1, buffer_.begin() + static_cast<long>(size_), buffer_.begin());
  --size_;
}

std::optional<N10Packet> N10Decoder::push(std::uint8_t byte)
{
  buffer_[size_++] = byte;
  while (size_ > 0 && !header_matches()) {
    drop_first();
  }
  if (size_ < packet_size) {
    return std::nullopt;
  }

  const auto sum = std::accumulate(buffer_.begin(), buffer_.end() - 1, 0U);
  if (static_cast<std::uint8_t>(sum) != buffer_.back()) {
    do {
      drop_first();
    } while (size_ > 0 && !header_matches());
    return std::nullopt;
  }
  size_ = 0;

  const auto word = [this](std::size_t at) {
    return static_cast<std::uint16_t>(buffer_[at] << 8 | buffer_[at + 1]);
  };
  N10Packet packet;
  packet.start_deg = word(start_angle_at) % 36000 / 100.0;
  packet.end_deg = word(end_angle_at) % 36000 / 100.0;
  for (std::size_t i = 0; i < points_per_packet; ++i) {
    const std::size_t at = points_at + i * point_size;
    packet.points[i] = {.distance_mm = word(at), .intensity = buffer_[at + 2]};
  }
  return packet;
}

ScanAssembler::ScanAssembler(double range_min_m, double range_max_m)
: range_min_m_(range_min_m), range_max_m_(range_max_m)
{
  clear(0.0);
}

void ScanAssembler::reset()
{
  clear(0.0);
  last_azimuth_deg_.reset();
  synchronized_ = false;
}

void ScanAssembler::clear(double start_s)
{
  scan_.ranges.fill(std::numeric_limits<float>::infinity());
  scan_.intensities.fill(0.0F);
  start_s_ = start_s;
  count_ = 0;
}

void ScanAssembler::insert(double azimuth_deg, const N10Point & point)
{
  ++count_;
  const double range_m = point.distance_mm / 1000.0;
  if (
    point.distance_mm == 0 || point.distance_mm == no_return || range_m < range_min_m_ ||
    range_m > range_max_m_) {
    return;
  }
  // Counter-clockwise angle in [-180, 180).
  const double angle_deg = azimuth_deg > 180.0 ? 360.0 - azimuth_deg : -azimuth_deg;
  const double angle_rad = angle_deg * std::numbers::pi / 180.0;
  const auto bin = static_cast<std::size_t>(
                     std::lround((angle_rad - scan_angle_min_rad) / scan_angle_increment_rad)) %
                   scan_bins;
  const auto range = static_cast<float>(range_m);
  if (range < scan_.ranges[bin]) {
    scan_.ranges[bin] = range;
    scan_.intensities[bin] = point.intensity;
  }
}

std::optional<Scan> ScanAssembler::add(const N10Packet & packet, double receipt_time_s)
{
  const double span = std::fmod(packet.end_deg - packet.start_deg + 360.0, 360.0);
  if (span > max_span_deg) {
    return std::nullopt;
  }

  std::optional<Scan> completed;
  for (std::size_t i = 0; i < points_per_packet; ++i) {
    const double azimuth =
      std::fmod(packet.start_deg + span * static_cast<double>(i) / (points_per_packet - 1), 360.0);
    if (last_azimuth_deg_ && azimuth < *last_azimuth_deg_ - 180.0) {
      if (synchronized_ && count_ >= min_points_per_revolution) {
        completed = scan_;
        completed->stamp_s = (start_s_ + receipt_time_s) / 2.0;
        completed->scan_time_s = receipt_time_s - start_s_;
      }
      synchronized_ = true;
      clear(receipt_time_s);
    }
    last_azimuth_deg_ = azimuth;
    insert(azimuth, packet.points[i]);
  }
  return completed;
}

}  // namespace r550_lidar
