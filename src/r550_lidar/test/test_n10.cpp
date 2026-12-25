#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <optional>
#include <vector>

#include "r550_lidar/n10.hpp"

namespace
{

using r550_lidar::N10Decoder;
using r550_lidar::N10Packet;
using r550_lidar::Scan;
using r550_lidar::ScanAssembler;
using Bytes = std::vector<std::uint8_t>;

void put(Bytes & bytes, std::size_t at, int value)
{
  bytes[at] = static_cast<std::uint8_t>(value >> 8);
  bytes[at + 1] = static_cast<std::uint8_t>(value);
}

Bytes frame(int start_cdeg, int end_cdeg, int distance_mm = 1000, int intensity = 100)
{
  Bytes bytes(58, 0);
  bytes[0] = 0xA5;
  bytes[1] = 0x5A;
  bytes[2] = 0x3A;
  put(bytes, 5, start_cdeg);
  for (int i = 0; i < 16; ++i) {
    put(bytes, 7 + 3 * std::size_t(i), distance_mm);
    bytes[9 + 3 * std::size_t(i)] = static_cast<std::uint8_t>(intensity);
  }
  put(bytes, 55, end_cdeg);
  bytes[57] = static_cast<std::uint8_t>(std::accumulate(bytes.begin(), bytes.end() - 1, 0U));
  return bytes;
}

std::vector<N10Packet> feed(N10Decoder & decoder, const Bytes & bytes)
{
  std::vector<N10Packet> packets;
  for (const auto byte : bytes) {
    if (const auto packet = decoder.push(byte)) {
      packets.push_back(*packet);
    }
  }
  return packets;
}

/// A packet of 16 points at 0.8 degree spacing starting at `start_deg`.
N10Packet packet_at(double start_deg, std::uint16_t distance_mm = 1000)
{
  N10Packet packet;
  packet.start_deg = std::fmod(start_deg, 360.0);
  packet.end_deg = std::fmod(start_deg + 12.0, 360.0);
  packet.points.fill({distance_mm, 100});
  return packet;
}

std::size_t bin_of(double angle_deg)
{
  return static_cast<std::size_t>(std::lround((angle_deg + 180.0) / 0.8)) % 450;
}

/// Feeds whole revolutions of 30 packets and returns the completed scans.
std::vector<Scan> revolutions(ScanAssembler & assembler, int count, std::uint16_t distance_mm)
{
  std::vector<Scan> scans;
  for (int i = 0; i < count * 30; ++i) {
    const auto scan = assembler.add(packet_at(12.0 * (i % 30), distance_mm), i * 0.1 / 30);
    if (scan) {
      scans.push_back(*scan);
    }
  }
  return scans;
}

TEST(N10Decoder, ReadsAPacket)
{
  N10Decoder decoder;
  const auto packets = feed(decoder, frame(9000, 10200, 1234, 56));
  ASSERT_EQ(packets.size(), 1U);
  EXPECT_DOUBLE_EQ(packets[0].start_deg, 90.0);
  EXPECT_DOUBLE_EQ(packets[0].end_deg, 102.0);
  EXPECT_EQ(packets[0].points[15].distance_mm, 1234);
  EXPECT_EQ(packets[0].points[15].intensity, 56);
}

TEST(N10Decoder, KeepsTheFrameAfterACorruptOne)
{
  N10Decoder decoder;
  Bytes bytes = frame(0, 1200);
  bytes.back() ^= 0x01;
  const Bytes good = frame(1200, 2400);
  bytes.insert(bytes.end(), good.begin(), good.end());
  const auto packets = feed(decoder, bytes);
  ASSERT_EQ(packets.size(), 1U);
  EXPECT_DOUBLE_EQ(packets[0].start_deg, 12.0);
}

TEST(N10Decoder, FindsAFrameInsideATruncatedOne)
{
  N10Decoder decoder;
  Bytes bytes = frame(0, 1200);
  bytes.resize(20);
  const Bytes good = frame(1200, 2400);
  bytes.insert(bytes.end(), good.begin(), good.end());
  const auto packets = feed(decoder, bytes);
  ASSERT_EQ(packets.size(), 1U);
  EXPECT_DOUBLE_EQ(packets[0].start_deg, 12.0);
}

TEST(N10Decoder, IgnoresHeaderBytesInThePayload)
{
  N10Decoder decoder;
  // 0xA55A is a valid distance.
  Bytes bytes = frame(0, 1200, 0xA55A, 0x3A);
  const Bytes next = frame(1200, 2400);
  bytes.insert(bytes.end(), next.begin(), next.end());
  EXPECT_EQ(feed(decoder, bytes).size(), 2U);
}

TEST(ScanAssembler, DiscardsThePartialFirstRevolution)
{
  ScanAssembler assembler(0.1, 12.0);
  const auto scans = revolutions(assembler, 3, 1000);
  // The third revolution ends exactly on the last point fed.
  ASSERT_EQ(scans.size(), 2U);
  EXPECT_NEAR(scans[0].scan_time_s, 0.1, 1e-9);
  EXPECT_NEAR(scans[0].stamp_s, (29 + 59) / 2.0 * 0.1 / 30, 1e-9);
  EXPECT_TRUE(std::ranges::all_of(scans[0].ranges, [](float r) { return r == 1.0F; }));
}

TEST(ScanAssembler, PutsClockwiseAzimuthsOnTheRight)
{
  ScanAssembler assembler(0.1, 12.0);
  std::optional<Scan> result;
  for (int i = 0; i < 90; ++i) {
    // A single near object at raw azimuth 90 degrees.
    const double start = 12.0 * (i % 30);
    auto packet = packet_at(start, 2000);
    if (start == 84.0) {
      packet.points[7].distance_mm = 500;  // 84 + 7 * 0.8 = 89.6 degrees
    }
    if (const auto scan = assembler.add(packet, 0.0)) {
      result = scan;
    }
  }
  ASSERT_TRUE(result);
  const Scan scan = result.value_or(Scan{});
  EXPECT_FLOAT_EQ(scan.ranges[bin_of(-89.6)], 0.5F);
  EXPECT_FLOAT_EQ(scan.ranges[bin_of(89.6)], 2.0F);
}

TEST(ScanAssembler, InterpolatesAcrossTheWrap)
{
  ScanAssembler assembler(0.1, 12.0);
  assembler.add(packet_at(340.0), 0.0);
  // Starts before 360 and ends after it, then completes one revolution.
  assembler.add(packet_at(352.0), 0.0);
  std::optional<Scan> result;
  for (int i = 0; i < 31 && !result; ++i) {
    result = assembler.add(packet_at(4.0 + 12.0 * i), 0.0);
  }
  ASSERT_TRUE(result);
  EXPECT_TRUE(
    std::ranges::all_of(result.value_or(Scan{}).ranges, [](float r) { return r == 1.0F; }));
}

TEST(ScanAssembler, ReportsNoReturnAsInfinity)
{
  for (const std::uint16_t distance : {0, 0xFFFF, 50, 13000}) {
    ScanAssembler assembler(0.1, 12.0);
    const auto scans = revolutions(assembler, 3, distance);
    ASSERT_EQ(scans.size(), 2U);
    EXPECT_TRUE(std::ranges::all_of(scans[0].ranges, [](float r) { return std::isinf(r); }))
      << distance;
    EXPECT_TRUE(std::ranges::all_of(scans[0].intensities, [](float i) { return i == 0.0F; }));
  }
}

TEST(ScanAssembler, DropsSparseRevolutionsAndImpossibleSpans)
{
  ScanAssembler assembler(0.1, 12.0);
  for (int i = 0; i < 30; ++i) {
    // Every third packet only: fewer than 225 points per revolution.
    EXPECT_FALSE(assembler.add(packet_at(36.0 * (i % 10)), 0.0));
  }
  auto wide = packet_at(0.0);
  wide.end_deg = 100.0;
  EXPECT_FALSE(assembler.add(wide, 0.0));
}

}  // namespace
