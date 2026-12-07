#include <gtest/gtest.h>
#include "nav2_astar_planner/map_utils.hpp"

using namespace nav2_astar_planner;

const MapInfo kMap{8, 5, 0.1, -1.0, -0.5};

TEST(MapUtils, MapToWorld)
{
  auto w = mapToWorld(0, 2, kMap);
  // cell (0, 2) center = origin + (cell + 0.5) * res
  EXPECT_NEAR(w.x, -0.95, 1e-9);   // -1.0 + 0.5 * 0.1
  EXPECT_NEAR(w.y, -0.25, 1e-9);   // -0.5 + 2.5 * 0.1
}

TEST(MapUtils, WorldToMapInside)
{
  auto c = worldToMap(-0.95, -0.25, kMap);
  EXPECT_TRUE(c.valid);
  EXPECT_EQ(c.x, 0);
  EXPECT_EQ(c.y, 2);
}

TEST(MapUtils, WorldToMapJustLeftOfMap)   // floor vs cast test!
{
  // x = -1.05 is half a cell left of the map edge (-1.0):
  // (-1.05 + 1.0) / 0.1 = -0.5 → floor = -1 → invalid   ((int) cast would give 0 → wrongly valid)
  auto c = worldToMap(-1.05, -0.25, kMap);
  EXPECT_FALSE(c.valid);
}

TEST(MapUtils, RoundTrip)
{
  for (int y = 0; y < kMap.height; ++y) {
    for (int x = 0; x < kMap.width; ++x) {
      auto w = mapToWorld(x, y, kMap);
      auto c = worldToMap(w.x, w.y, kMap);
      EXPECT_TRUE(c.valid);
      EXPECT_EQ(c.x, x);
      EXPECT_EQ(c.y, y);
    }
  }
}