#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include "r550_navigation/route_file.hpp"

namespace
{

using r550_navigation::load_route;
using r550_navigation::Route;
using r550_navigation::save_route;

std::string file_with(const std::string & content)
{
  const auto path = std::filesystem::path(testing::TempDir()) / "route.yaml";
  std::ofstream(path) << content;
  return path.string();
}

TEST(RouteFile, RoundTrips)
{
  const std::string path = file_with("");
  save_route(
    path, Route{.frame_id = "map", .poses = {{.x_m = 1.5, .y_m = -2.0, .yaw_rad = 3.1}, {}}});
  const Route route = load_route(path);
  EXPECT_EQ(route.frame_id, "map");
  ASSERT_EQ(route.poses.size(), 2U);
  EXPECT_DOUBLE_EQ(route.poses[0].x_m, 1.5);
  EXPECT_DOUBLE_EQ(route.poses[0].y_m, -2.0);
  EXPECT_DOUBLE_EQ(route.poses[0].yaw_rad, 3.1);
  EXPECT_FALSE(std::filesystem::exists(path + ".tmp"));
}

TEST(RouteFile, RejectsBadFiles)
{
  for (const char * content :
       {"", "frame_id: map\nposes: []\n", "poses: [[0, 0, 0]]\n",
        "frame_id: map\nposes: [[1, 2]]\n", "frame_id: map\nposes: [[a, 0, 0]]\n",
        "frame_id: map\nposes: [[.nan, 0, 0]]\n", "{{{"}) {
    EXPECT_THROW(load_route(file_with(content)), std::runtime_error) << content;
  }
  EXPECT_THROW(load_route("/nonexistent/route.yaml"), std::runtime_error);
}

TEST(RouteFile, ReportsAnUnwritablePath)
{
  EXPECT_THROW(save_route("/nonexistent/route.yaml", Route{}), std::runtime_error);
}

}  // namespace
