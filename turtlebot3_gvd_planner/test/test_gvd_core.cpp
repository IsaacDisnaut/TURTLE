#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <vector>

#include "turtlebot3_gvd_planner/gvd_core.hpp"

using turtlebot3_gvd_planner::GVDCore;
using turtlebot3_gvd_planner::GVDParams;

namespace
{
constexpr uint8_t L = 254;

// 60 x 21 corridor: walls on rows 0 and 20, obstacle block at x 28..31, y 6..8
// (below the centre line). Free gap above the block: rows 9..19 (11 cells),
// below: rows 1..5 (5 cells).
std::vector<uint8_t> corridorWithObstacle(int w, int h)
{
  std::vector<uint8_t> m(w * h, 0);
  for (int x = 0; x < w; ++x) {
    m[x] = L;
    m[(h - 1) * w + x] = L;
  }
  for (int y = 6; y <= 8; ++y) {
    for (int x = 28; x <= 31; ++x) {
      m[y * w + x] = L;
    }
  }
  return m;
}
}  // namespace

TEST(GVDCore, DistanceFieldIsEuclidean)
{
  const int w = 60, h = 21;
  auto m = corridorWithObstacle(w, h);
  GVDCore c;
  c.compute(w, h, m.data(), GVDParams{});
  EXPECT_FLOAT_EQ(c.distance(5, 0), 0.0f);
  EXPECT_NEAR(c.distance(5, 10), 10.0f, 1e-4);  // centre of empty corridor
  EXPECT_NEAR(c.distance(29, 11), 3.0f, 1e-4);  // 3 cells above the block
}

TEST(GVDCore, GVDRunsAlongCorridorCentre)
{
  const int w = 60, h = 21;
  auto m = corridorWithObstacle(w, h);
  GVDCore c;
  c.compute(w, h, m.data(), GVDParams{});
  // Far from the block the GVD is the corridor centre line (row 10, ties may give 9/11).
  for (int x = 5; x < 15; ++x) {
    bool hit = c.onGVD(x, 9) || c.onGVD(x, 10) || c.onGVD(x, 11);
    EXPECT_TRUE(hit) << "x=" << x;
    EXPECT_FALSE(c.onGVD(x, 3));
    EXPECT_FALSE(c.onGVD(x, 17));
  }
  // Above the block the GVD lies midway between block top (y=8) and wall (y=20): y ~ 14.
  bool above = false;
  for (int y = 13; y <= 15; ++y) {
    above = above || c.onGVD(29, y);
  }
  EXPECT_TRUE(above);
}

TEST(GVDCore, PathTakesWideGapAtMaxClearance)
{
  const int w = 60, h = 21;
  auto m = corridorWithObstacle(w, h);
  GVDCore c;
  GVDParams p;
  p.min_clearance = 2.0;
  c.compute(w, h, m.data(), p);
  std::vector<GVDCore::Cell> path;
  ASSERT_TRUE(c.plan({2, 10}, {57, 10}, path));
  EXPECT_EQ(path.front(), (GVDCore::Cell{2, 10}));
  EXPECT_EQ(path.back(), (GVDCore::Cell{57, 10}));
  float min_clear = 1e9f;
  for (const auto & cell : path) {
    if (cell.first >= 27 && cell.first <= 32) {
      EXPECT_GE(cell.second, 12) << "passes too close to the block at x=" << cell.first;
      EXPECT_LE(cell.second, 16);
    }
    if (cell.first > 4 && cell.first < 55) {
      min_clear = std::min(min_clear, c.distance(cell.first, cell.second));
    }
  }
  EXPECT_GE(min_clear, 4.0f);  // narrow side (5 cells) would give <= 3
}

TEST(GVDCore, StartInsideInflationStillPlans)
{
  const int w = 60, h = 21;
  auto m = corridorWithObstacle(w, h);
  m[1 * w + 2] = 253;  // start cell inscribed
  GVDCore c;
  c.compute(w, h, m.data(), GVDParams{});
  std::vector<GVDCore::Cell> path;
  EXPECT_TRUE(c.plan({2, 1}, {57, 10}, path));
}

TEST(GVDCore, BlockedGoalFails)
{
  const int w = 60, h = 21;
  auto m = corridorWithObstacle(w, h);
  for (int y = 1; y < h - 1; ++y) {
    m[y * w + 40] = L;  // wall across the corridor
  }
  GVDCore c;
  c.compute(w, h, m.data(), GVDParams{});
  std::vector<GVDCore::Cell> path;
  EXPECT_FALSE(c.plan({2, 10}, {57, 10}, path));
}

TEST(GVDCore, BestFirstStaysOnGVDAndTakesWideGap)
{
  const int w = 60, h = 21;
  auto m = corridorWithObstacle(w, h);
  GVDCore c;
  GVDParams p;
  p.min_clearance = 2.0;
  p.best_first = true;
  c.compute(w, h, m.data(), p);
  std::vector<GVDCore::Cell> path;
  ASSERT_TRUE(c.plan({2, 10}, {57, 10}, path));
  EXPECT_FALSE(c.usedFallback());
  EXPECT_EQ(path.front(), (GVDCore::Cell{2, 10}));
  EXPECT_EQ(path.back(), (GVDCore::Cell{57, 10}));
  for (size_t k = 1; k < path.size(); ++k) {   // 8-connected, no jumps
    EXPECT_LE(std::abs(path[k].first - path[k - 1].first), 1);
    EXPECT_LE(std::abs(path[k].second - path[k - 1].second), 1);
  }
  int on = 0;
  for (const auto & cell : path) {
    on += c.onGVD(cell.first, cell.second);
    if (cell.first >= 27 && cell.first <= 32) {
      EXPECT_GE(cell.second, 12) << "x=" << cell.first;
    }
  }
  EXPECT_GE(on, static_cast<int>(path.size()) - 6);   // only the start/goal links are off-GVD
}

TEST(GVDCore, BestFirstFallsBackToAStarWhenGVDIsBroken)
{
  // Pinch: a 5-cell gap (rows 8..12) at x=30. With min_clearance 3.5 the GVD vanishes in the
  // pinch (max clearance there is 3) but the robot still fits -> best-first fails, A* plans.
  const int w = 60, h = 21;
  std::vector<uint8_t> m(w * h, 0);
  for (int x = 0; x < w; ++x) {
    m[x] = L;
    m[(h - 1) * w + x] = L;
  }
  for (int y = 1; y < h - 1; ++y) {
    if (y < 8 || y > 12) {
      m[y * w + 30] = L;
    }
  }
  GVDCore c;
  GVDParams p;
  p.min_clearance = 3.5;
  p.best_first = true;
  c.compute(w, h, m.data(), p);
  EXPECT_FALSE(c.onGVD(30, 10));
  std::vector<GVDCore::Cell> path;
  ASSERT_TRUE(c.plan({2, 10}, {57, 10}, path));
  EXPECT_TRUE(c.usedFallback());
  EXPECT_EQ(path.back(), (GVDCore::Cell{57, 10}));
}

TEST(GVDCore, BestFirstEdgePenaltyAvoidsNarrowGap)
{
  // corridorWithObstacle: narrow gap below the block (rows 1..5, clearance ~3 cells), wide gap
  // above (rows 9..19, ~6). Plain greedy best-first (no bias, no penalty) takes the narrow
  // one; the edge penalty alone makes the narrow gap "look further" and the wide one wins.
  const int w = 60, h = 21;
  auto m = corridorWithObstacle(w, h);
  GVDParams p;
  p.min_clearance = 2.0;
  p.preferred_clearance = 6.0;
  p.best_first = true;
  p.clearance_bias = 0.0;
  auto yAt30 = [](const std::vector<GVDCore::Cell> & path) {
      for (const auto & c : path) {
        if (c.first == 30) {return c.second;}
      }
      return -1;
    };
  GVDCore greedy;
  p.edge_penalty = 0.0;
  greedy.compute(w, h, m.data(), p);
  std::vector<GVDCore::Cell> a;
  ASSERT_TRUE(greedy.plan({2, 10}, {57, 10}, a));
  GVDCore safe;
  p.edge_penalty = 3.0;
  safe.compute(w, h, m.data(), p);
  std::vector<GVDCore::Cell> b;
  ASSERT_TRUE(safe.plan({2, 10}, {57, 10}, b));
  EXPECT_LT(yAt30(a), 6) << "plain greedy takes the narrow gap";
  EXPECT_GT(yAt30(b), 8) << "edge penalty takes the wide gap";
  EXPECT_GT(safe.distance(30, yAt30(b)), greedy.distance(30, yAt30(a)) + 2.0f);
}

// Optional: GVD_TEST_MAP=<file> with "w h sx sy gx gy" then w*h raw costs (row-major).
// Prints the path and its clearance so a real costmap can be checked by hand.
TEST(GVDCore, RealCostmapFromFile)
{
  const char * f = std::getenv("GVD_TEST_MAP");
  if (!f) {
    GTEST_SKIP() << "GVD_TEST_MAP not set";
  }
  std::ifstream in(f);
  int w, h, sx, sy, gx, gy;
  in >> w >> h >> sx >> sy >> gx >> gy;
  std::vector<uint8_t> m(w * h);
  for (auto & v : m) {
    int x;
    in >> x;
    v = static_cast<uint8_t>(x);
  }
  GVDCore c;
  GVDParams p;
  p.min_clearance = 0.113 / 0.05;
  p.preferred_clearance = 0.3 / 0.05;
  p.best_first = std::getenv("GVD_BEST_FIRST") != nullptr;
  c.compute(w, h, m.data(), p);
  std::vector<GVDCore::Cell> path;
  ASSERT_TRUE(c.plan({sx, sy}, {gx, gy}, path));
  std::cout << "fallback used: " << c.usedFallback() << std::endl;
  std::ofstream out(std::string(f) + ".path");
  for (const auto & cell : path) {
    out << cell.first << " " << cell.second << " " << c.distance(cell.first, cell.second) <<
      " " << (c.onGVD(cell.first, cell.second) ? 1 : 0) << "\n";
  }
  std::ofstream g(std::string(f) + ".gvd");
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      g << (c.onGVD(x, y) ? 1 : 0) << (x + 1 < w ? " " : "\n");
    }
  }
}
