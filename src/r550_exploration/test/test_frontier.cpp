#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "r550_exploration/frontier.hpp"

namespace
{

using r550_exploration::find_frontiers;
using r550_exploration::Frontier;
using r550_exploration::Grid;
using r550_exploration::Point;

/// '.' free, '#' occupied, ' ' unknown; the first row is y = 0; cells are 0.1 m.
struct Drawing
{
  explicit Drawing(const std::vector<std::string> & rows) : width(rows.front().size())
  {
    for (const auto & row : rows) {
      EXPECT_EQ(row.size(), width);
      for (const char c : row) {
        cells.push_back(static_cast<std::int8_t>(c == '.' ? 0 : c == '#' ? 100 : -1));
      }
    }
    height = rows.size();
  }

  [[nodiscard]] Grid grid() const
  {
    return {.width = width, .height = height, .resolution_m = 0.1, .cells = cells};
  }

  std::size_t width;
  std::size_t height{};
  std::vector<std::int8_t> cells;
};

std::vector<Frontier> search(
  const Drawing & drawing, const Point & robot, const std::vector<Point> & blacklist = {})
{
  const auto result = find_frontiers(drawing.grid(), robot, {}, blacklist);
  EXPECT_TRUE(result);
  return result.value_or(std::vector<Frontier>{});
}

const Drawing closed_room{{
  "########",
  "#......#",
  "#......#",
  "#......#",
  "########",
  "        ",
}};

// A door of four cells in the right wall.
const Drawing room_with_door{{
  "########  ",
  "#......#  ",
  "#.......  ",
  "#.......  ",
  "#.......  ",
  "#.......  ",
  "########  ",
}};

TEST(Frontier, ClosedRoomHasNone)
{
  EXPECT_TRUE(search(closed_room, {.x_m = 0.25, .y_m = 0.25}).empty());
}

TEST(Frontier, FindsTheDoor)
{
  const auto frontiers = search(room_with_door, {.x_m = 0.15, .y_m = 0.35});
  ASSERT_EQ(frontiers.size(), 1U);
  EXPECT_NEAR(frontiers[0].goal.x_m, 0.75, 1e-9);
  EXPECT_NEAR(frontiers[0].goal.y_m, 0.35, 0.051);
  EXPECT_NEAR(frontiers[0].size_m, 0.4, 1e-9);
  EXPECT_NEAR(frontiers[0].distance_m, 0.65, 0.11);
}

TEST(Frontier, IgnoresShortAndUnreachableOnes)
{
  const Drawing drawing{{
    "########## ",
    "#...#....# ",
    "#...#....  ",
    "#...#....  ",
    "#...#....  ",
    "#...#....  ",
    "########## ",
  }};
  EXPECT_TRUE(search(drawing, {.x_m = 0.25, .y_m = 0.25}).empty());

  const Drawing narrow{{
    "####  ",
    "#...  ",
    "#..#  ",
    "####  ",
  }};
  EXPECT_TRUE(search(narrow, {.x_m = 0.15, .y_m = 0.15}).empty());
}

TEST(Frontier, SearchesFromTheNearestFreeCell)
{
  // The robot stands on an unknown cell just outside the room.
  EXPECT_EQ(search(room_with_door, {.x_m = 0.85, .y_m = 0.35}).size(), 1U);
  EXPECT_FALSE(find_frontiers(room_with_door.grid(), {.x_m = 2.0, .y_m = 2.0}, {}));
}

TEST(Frontier, SkipsBlacklistedGoals)
{
  const Point robot{.x_m = 0.15, .y_m = 0.35};
  EXPECT_TRUE(search(room_with_door, robot, {{.x_m = 0.8, .y_m = 0.3}}).empty());
  EXPECT_EQ(search(room_with_door, robot, {{.x_m = 0.2, .y_m = 0.3}}).size(), 1U);
}

TEST(Frontier, PrefersTheCloserOne)
{
  // A corridor that is open at both ends.
  const Drawing corridor{{
    "##############",
    " ............ ",
    " ............ ",
    " ............ ",
    "##############",
  }};
  const auto left = search(corridor, {.x_m = 0.25, .y_m = 0.25});
  ASSERT_EQ(left.size(), 2U);
  EXPECT_LT(left.front().goal.x_m, 0.2);
  const auto right = search(corridor, {.x_m = 1.15, .y_m = 0.25});
  ASSERT_EQ(right.size(), 2U);
  EXPECT_GT(right.front().goal.x_m, 1.2);
}

}  // namespace
