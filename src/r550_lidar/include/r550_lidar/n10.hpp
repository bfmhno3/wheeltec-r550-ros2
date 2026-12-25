// Decoding of the Leishen N10 serial stream. Azimuths are clockwise from the front of the lidar.

#ifndef R550_LIDAR_N10_HPP_
#define R550_LIDAR_N10_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>

namespace r550_lidar
{

constexpr std::size_t packet_size = 58;
constexpr std::size_t points_per_packet = 16;

struct N10Point
{
  std::uint16_t distance_mm{};
  std::uint8_t intensity{};
};

struct N10Packet
{
  double start_deg{};
  double end_deg{};
  std::array<N10Point, points_per_packet> points{};
};

/// Finds packets in a byte stream; a bad frame costs only its first byte.
class N10Decoder
{
public:
  /// Returns the packet when `byte` completes a valid one.
  std::optional<N10Packet> push(std::uint8_t byte);

private:
  [[nodiscard]] bool header_matches() const;
  void drop_first();

  std::array<std::uint8_t, packet_size> buffer_{};
  std::size_t size_{};
};

constexpr std::size_t scan_bins = 450;
constexpr double scan_angle_min_rad = -std::numbers::pi;
constexpr double scan_angle_increment_rad = 2.0 * std::numbers::pi / scan_bins;

/// One revolution, counter-clockwise from scan_angle_min_rad.
struct Scan
{
  std::array<float, scan_bins> ranges{};
  std::array<float, scan_bins> intensities{};
  /// Middle of the revolution.
  double stamp_s{};
  double scan_time_s{};
};

/// Collects packets into revolutions.
class ScanAssembler
{
public:
  ScanAssembler(double range_min_m, double range_max_m);

  /// Returns the previous revolution when `packet` starts a new one.
  std::optional<Scan> add(const N10Packet & packet, double receipt_time_s);

  /// Forgets the data collected so far.
  void reset();

private:
  void clear(double start_s);
  void insert(double azimuth_deg, const N10Point & point);

  double range_min_m_;
  double range_max_m_;
  Scan scan_;
  double start_s_{};
  std::size_t count_{};
  std::optional<double> last_azimuth_deg_;
  /// False until the first wrap: the data before it is only part of a revolution.
  bool synchronized_{};
};

}  // namespace r550_lidar

#endif  // R550_LIDAR_N10_HPP_
