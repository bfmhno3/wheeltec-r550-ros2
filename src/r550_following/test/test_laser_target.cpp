#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

#include "r550_following/laser_target.hpp"

namespace
{

using r550_following::find_objects;
using r550_following::Position;
using r550_following::TargetTracker;

constexpr double increment = 2.0 * std::numbers::pi / 450;

/// A full turn with nothing in it, to draw objects into.
struct Scan
{
  std::vector<float> ranges = std::vector<float>(450, std::numeric_limits<float>::infinity());

  /// `beams` beams of `range_m` centred on `bearing_deg`.
  Scan & object(double bearing_deg, float range_m, int beams)
  {
    const auto centre = std::lround((bearing_deg + 180.0) * std::numbers::pi / 180.0 / increment);
    for (long i = centre - beams / 2; i < centre - beams / 2 + beams; ++i) {
      ranges[static_cast<std::size_t>((i + 450) % 450)] = range_m;
    }
    return *this;
  }

  [[nodiscard]] std::vector<Position> objects(double max_range_m = 3.0) const
  {
    return find_objects(
      {.angle_min_rad = -std::numbers::pi, .angle_increment_rad = increment, .ranges = ranges},
      max_range_m);
  }
};

TEST(LaserTarget, FollowsTheNearestObjectFirst)
{
  TargetTracker tracker(0.4);
  const auto target =
    tracker.update(Scan().object(0, 2.0F, 11).object(90, 1.0F, 15).objects(), 0.0);
  ASSERT_TRUE(target);
  EXPECT_NEAR(target.value_or(Position{}).y_m, 1.0, 0.01);
}

TEST(LaserTarget, IgnoresWallsNoiseAndDistantObjects)
{
  // A wall of 90 degrees at 1 m is wider than 0.6 m, two beams are too few.
  EXPECT_TRUE(Scan().object(0, 1.0F, 113).object(90, 1.0F, 2).objects().empty());
  EXPECT_TRUE(Scan().object(0, 3.5F, 11).objects().empty());
  // Too narrow.
  EXPECT_TRUE(Scan().object(0, 0.3F, 3).objects().empty());
}

TEST(LaserTarget, JoinsAnObjectBehindTheRobot)
{
  const auto objects = Scan().object(180, 1.0F, 15).objects();
  ASSERT_EQ(objects.size(), 1U);
  EXPECT_NEAR(objects[0].x_m, -1.0, 0.01);
  EXPECT_NEAR(objects[0].y_m, 0.0, 0.01);
}

TEST(LaserTarget, KeepsItsTargetAndReacquiresAfterASecond)
{
  TargetTracker tracker(0.4);
  ASSERT_TRUE(tracker.update(Scan().object(0, 1.5F, 11).objects(), 0.0));
  // A nearer object elsewhere does not take over.
  const auto kept = tracker.update(Scan().object(3, 1.5F, 11).object(90, 0.8F, 15).objects(), 0.1);
  EXPECT_NEAR(kept.value_or(Position{}).x_m, 1.5, 0.01);
  // The target is gone: nothing for a second, then the other object.
  const auto others = Scan().object(90, 0.8F, 15).objects();
  EXPECT_FALSE(tracker.update(others, 0.6));
  EXPECT_FALSE(tracker.update(others, 1.0));
  const auto found = tracker.update(others, 1.2);
  EXPECT_NEAR(found.value_or(Position{}).y_m, 0.8, 0.01);
}

}  // namespace
