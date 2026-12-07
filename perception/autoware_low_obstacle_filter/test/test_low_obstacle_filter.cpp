// Copyright 2026 IRISA
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/low_obstacle_filter/low_obstacle_filter.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <random>
#include <vector>

using autoware::low_obstacle_filter::LowObstacleFilter;
using autoware::low_obstacle_filter::Params;
using autoware::low_obstacle_filter::Point3;
using autoware::low_obstacle_filter::Stats;

namespace
{
// ground plane z = z0 + slope * x, sampled every `step` m with small noise
void add_ground(
  std::vector<Point3> & pts, float z0 = -0.3F, float slope = 0.0F, float step = 0.1F,
  std::mt19937 * rng = nullptr)
{
  std::normal_distribution<float> n(0.0F, 0.01F);
  for (float x = -8.0F; x <= 8.0F; x += step) {
    for (float y = -4.0F; y <= 4.0F; y += step) {
      pts.push_back({x, y, z0 + slope * x + (rng ? n(*rng) : 0.0F)});
    }
  }
}

// box of points from z_bottom to z_top over the xy rectangle
void add_box(
  std::vector<Point3> & pts, float x0, float x1, float y0, float y1, float zb, float zt,
  float step = 0.05F)
{
  for (float x = x0; x <= x1 + 1e-4F; x += step) {
    for (float y = y0; y <= y1 + 1e-4F; y += step) {
      for (float z = zb; z <= zt + 1e-4F; z += step) pts.push_back({x, y, z});
    }
  }
}

// terrain z = h(x, y), sampled every `step` m
void add_terrain(
  std::vector<Point3> & pts, const std::function<float(float, float)> & h, float step = 0.1F)
{
  for (float x = -8.0F; x <= 8.0F; x += step) {
    for (float y = -4.0F; y <= 4.0F; y += step) pts.push_back({x, y, h(x, y)});
  }
}

// height of a ramp that starts at x0 with slope `deg` and is flat again after `len` m
float ramp(float x, float x0, float deg, float len = 1e9F)
{
  return std::tan(deg * static_cast<float>(M_PI) / 180.0F) * std::clamp(x - x0, 0.0F, len);
}

// largest |estimated ground - true ground| on the path (|y| < 0.5) for x in [x0, x1]
float worst_ground_error(
  const LowObstacleFilter & f, const std::function<float(float, float)> & h, float x0, float x1)
{
  float worst = 0.0F;
  for (float x = x0; x <= x1; x += 0.05F) {
    for (float y = -0.5F; y <= 0.5F; y += 0.1F) {
      worst = std::max(worst, std::fabs(f.ground_height(x, y) - h(x, y)));
    }
  }
  return worst;
}

std::size_t count_in(const std::vector<Point3> & pts, float x0, float x1, float y0, float y1)
{
  std::size_t n = 0;
  for (const auto & p : pts) {
    if (p.x >= x0 && p.x <= x1 && p.y >= y0 && p.y <= y1) ++n;
  }
  return n;
}
}  // namespace

TEST(LowObstacleFilter, EmptyInputGivesEmptyOutput)
{
  LowObstacleFilter f(Params{});
  Stats st;
  EXPECT_TRUE(f.filter({}, {}, &st).empty());
  std::vector<Point3> ground;
  add_ground(ground);
  EXPECT_TRUE(f.filter(ground, {}, &st).empty());
  EXPECT_EQ(st.output_points, 0U);
  // obstacles but no ground source: falls back to fallback_z, must not crash
  std::vector<Point3> obs;
  add_box(obs, 2.0F, 2.5F, -0.2F, 0.2F, 0.05F, 0.3F);
  EXPECT_NO_THROW(f.filter({}, obs, &st));
}

TEST(LowObstacleFilter, LyingPersonIsKept)
{
  std::vector<Point3> ground;
  add_ground(ground);
  // body 1.7 m x 0.4 m, 0.3 m high, lying across the path
  std::vector<Point3> obs;
  add_box(obs, 2.0F, 2.4F, -0.85F, 0.85F, -0.25F, 0.0F);
  for (const auto & p : obs) ground.push_back(p);
  LowObstacleFilter f(Params{});
  Stats st;
  const auto out = f.filter(ground, obs, &st);
  EXPECT_EQ(st.kept_clusters, 1U);
  EXPECT_GT(count_in(out, 2.0F, 2.4F, -0.85F, 0.85F), 50U);
}

TEST(LowObstacleFilter, SittingPersonUnderOneMetreIsKept)
{
  std::vector<Point3> ground;
  add_ground(ground);
  std::vector<Point3> obs;
  add_box(obs, 2.0F, 2.5F, -0.25F, 0.25F, -0.25F, 0.55F);  // top 0.85 m above ground
  for (const auto & p : obs) ground.push_back(p);
  LowObstacleFilter f(Params{});
  EXPECT_FALSE(f.filter(ground, obs).empty());
}

TEST(LowObstacleFilter, SpeedBumpIsIgnored)
{
  std::vector<Point3> ground;
  add_ground(ground);
  // 0.10 m high bump across the whole lane (ground seg let it through)
  std::vector<Point3> obs;
  add_box(obs, 2.0F, 2.4F, -2.0F, 2.0F, -0.27F, -0.2F);
  for (const auto & p : obs) ground.push_back(p);
  LowObstacleFilter f(Params{});
  EXPECT_TRUE(f.filter(ground, obs).empty());
}

TEST(LowObstacleFilter, PoleBottomsInNarrowPassageAreRemoved)
{
  std::vector<Point3> ground;
  add_ground(ground);
  // two thin poles 1 m apart, 1.5 m tall, sampled like a lidar column
  std::vector<Point3> obs;
  for (float y : {-0.5F, 0.5F}) {
    for (float x = 2.0F; x <= 2.06F; x += 0.03F) {
      for (float z = -0.25F; z <= 1.2F; z += 0.04F) obs.push_back({x, y, z});
    }
  }
  for (const auto & p : obs) ground.push_back(p);
  LowObstacleFilter f(Params{});
  Stats st;
  EXPECT_TRUE(f.filter(ground, obs, &st).empty());
  EXPECT_GT(st.removed_by_column, 0U);
}

TEST(LowObstacleFilter, TallClusterIsLeftToObjectPipeline)
{
  std::vector<Point3> ground;
  add_ground(ground);
  // wide 1.3 m tall box whose sides are sampled sparsely at the top: top > max_cluster_top
  std::vector<Point3> obs;
  add_box(obs, 2.0F, 2.6F, -0.3F, 0.3F, -0.25F, 0.95F, 0.1F);
  for (const auto & p : obs) ground.push_back(p);
  LowObstacleFilter f(Params{});
  EXPECT_TRUE(f.filter(ground, obs).empty());
}

TEST(LowObstacleFilter, SlopeDoesNotCauseFalsePositive)
{
  std::mt19937 rng(1);
  std::vector<Point3> ground;
  add_ground(ground, -0.3F, 0.08F, 0.1F, &rng);  // 8 % slope, ~1.3 m rise over the crop
  // ground segmentation is not perfect on a slope: pass a band of near-ground points as obstacles
  std::vector<Point3> obs;
  for (const auto & p : ground) {
    if (std::fmod(std::fabs(p.x * 7.0F + p.y * 3.0F), 1.0F) < 0.2F) obs.push_back({p.x, p.y, p.z + 0.04F});
  }
  LowObstacleFilter f(Params{});
  EXPECT_TRUE(f.filter(ground, obs).empty());
}

// The ground follows the trend of the surface: a ramp, a crest or a dip is ground at any
// slope (their own height equals the mean of two opposite neighbours), only something that
// sticks out of the trend over less than the 3-cell window is "covered".
TEST(LowObstacleFilter, SteepRampStaysGround)
{
  const auto h = [](float x, float) { return -0.3F + ramp(x, 1.0F, 15.0F); };
  std::vector<Point3> pts;
  add_terrain(pts, h);
  LowObstacleFilter f(Params{});
  f.update_ground(pts);
  // the old neighbourhood-minimum rule put the ground ~0.13 m under a 15 deg ramp
  EXPECT_LT(worst_ground_error(f, h, 1.5F, 6.5F), 0.05F);
}

TEST(LowObstacleFilter, CrestAndDipStayGround)
{
  const auto crest = [](float x, float) {
    return -0.3F + ramp(x, 1.0F, 8.0F, 3.0F) - ramp(x, 4.0F, 8.0F);
  };
  const auto dip = [](float x, float) {
    return -0.3F - ramp(x, 1.0F, 8.0F, 2.0F) + ramp(x, 3.0F, 8.0F, 2.0F);
  };
  for (const auto & h : {std::function<float(float, float)>(crest),
                         std::function<float(float, float)>(dip)}) {
    std::vector<Point3> pts;
    add_terrain(pts, h);
    LowObstacleFilter f(Params{});
    f.update_ground(pts);
    // below the 0.12 m obstacle height: the slope change itself is never an obstacle
    EXPECT_LT(worst_ground_error(f, h, 0.0F, 7.0F), 0.1F);
  }
}

TEST(LowObstacleFilter, NarrowBumpIsNotGround)
{
  // 0 0 0 1 2 3 1 0 0 : a 0.5 m wide, 0.3 m high body on flat ground is not taken as ground
  std::vector<Point3> pts;
  add_terrain(pts, [](float, float) { return -0.3F; });
  add_box(pts, 2.0F, 2.45F, -0.85F, 0.85F, -0.3F, 0.0F);
  LowObstacleFilter f(Params{});
  f.update_ground(pts);
  EXPECT_LT(f.ground_height(2.2F, 0.0F), -0.25F);
}

TEST(LowObstacleFilter, LyingPersonOnRampIsKept)
{
  const auto h = [](float x, float) { return -0.3F + ramp(x, -2.0F, 8.0F); };
  std::vector<Point3> ground;
  add_terrain(ground, h);
  std::vector<Point3> obs;
  const float zb = h(2.2F, 0.0F);
  add_box(obs, 2.0F, 2.45F, -0.85F, 0.85F, zb, zb + 0.3F);
  for (const auto & p : obs) ground.push_back(p);
  LowObstacleFilter f(Params{});
  Stats st;
  const auto out = f.filter(ground, obs, &st);
  EXPECT_EQ(st.kept_clusters, 1U);
  EXPECT_GT(count_in(out, 2.0F, 2.45F, -0.85F, 0.85F), 50U);
}

// The low percentile of a sloped cell lies near its downhill edge. Without correcting that,
// most points of a 15 deg ramp stand 5-8 cm above the estimated ground, above AEB v2's
// min_height, and chain everything tall beside the path (a wall) into one tall cluster.
TEST(LowObstacleFilter, SlopedGroundHasNoPercentileBias)
{
  for (const float deg : {10.0F, 15.0F}) {
    const auto h = [deg](float x, float) { return -0.3F + ramp(x, -8.0F, deg); };
    std::vector<Point3> pts;
    add_terrain(pts, h, 0.04F);
    Params p;
    LowObstacleFilter f(p);
    f.update_ground(pts);
    std::size_t above = 0;
    std::size_t n = 0;
    for (const auto & q : pts) {
      if (q.x < 1.0F || q.x > 4.0F || std::fabs(q.y) > 0.5F) continue;
      ++n;
      if (q.z - f.ground_height(q.x, q.y) > 0.05F) ++above;
    }
    ASSERT_GT(n, 100U);
    EXPECT_LT(static_cast<double>(above) / n, 0.02) << deg << " deg";

    // without the correction (the old behaviour) most of the ramp is above 5 cm
    p.ground_slope_correction = 0.0;
    LowObstacleFilter raw(p);
    raw.update_ground(pts);
    above = 0;
    for (const auto & q : pts) {
      if (q.x < 1.0F || q.x > 4.0F || std::fabs(q.y) > 0.5F) continue;
      if (q.z - raw.ground_height(q.x, q.y) > 0.05F) ++above;
    }
    if (deg > 12.0F) {
      EXPECT_GT(static_cast<double>(above) / n, 0.5);
    }
  }
}

TEST(LowObstacleFilter, SlopeCorrectionLeavesFlatGroundAlone)
{
  std::vector<Point3> pts;
  add_terrain(pts, [](float, float) { return -0.3F; });
  LowObstacleFilter f(Params{});
  f.update_ground(pts);
  EXPECT_NEAR(f.ground_height(2.2F, 0.1F), -0.3F, 1e-3F);
}

TEST(LowObstacleFilter, TooFewPointsIsNoise)
{
  std::vector<Point3> ground;
  add_ground(ground);
  std::vector<Point3> obs{{2.0F, 0.0F, 0.0F}, {2.05F, 0.0F, 0.0F}, {2.1F, 0.0F, 0.0F}};
  LowObstacleFilter f(Params{});
  EXPECT_TRUE(f.filter(ground, obs).empty());
}

TEST(LowObstacleFilter, OutsideCropIsIgnored)
{
  std::vector<Point3> ground;
  add_ground(ground);
  std::vector<Point3> obs;
  add_box(obs, 9.0F, 9.4F, -0.5F, 0.5F, -0.25F, 0.0F);
  LowObstacleFilter f(Params{});
  EXPECT_TRUE(f.filter(ground, obs).empty());
}

TEST(LowObstacleFilter, ParamUpdateTakesEffect)
{
  std::vector<Point3> ground;
  add_ground(ground);
  std::vector<Point3> obs;
  add_box(obs, 2.0F, 2.4F, -0.85F, 0.85F, -0.25F, -0.1F);  // top 0.2 m
  for (const auto & p : obs) ground.push_back(p);
  Params p;
  LowObstacleFilter f(p);
  EXPECT_FALSE(f.filter(ground, obs).empty());
  p.min_height = 0.25;
  f.set_params(p);
  EXPECT_TRUE(f.filter(ground, obs).empty());
}

TEST(LowObstacleFilter, RealisticSizeRunsFast)
{
  std::mt19937 rng(2);
  std::uniform_real_distribution<float> ux(-8.0F, 8.0F), uy(-4.0F, 4.0F), uz(-0.3F, 1.5F);
  std::vector<Point3> ground;
  add_ground(ground, -0.3F, 0.0F, 0.05F, &rng);  // ~51k points
  std::vector<Point3> obs;
  for (int i = 0; i < 20000; ++i) obs.push_back({ux(rng), uy(rng), uz(rng)});
  for (const auto & p : obs) ground.push_back(p);
  LowObstacleFilter f(Params{});
  f.filter(ground, obs);  // warm up allocations
  const auto t0 = std::chrono::steady_clock::now();
  constexpr int kRuns = 20;
  for (int i = 0; i < kRuns; ++i) f.filter(ground, obs);
  const double ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / kRuns;
  std::printf("filter on %zu + %zu points: %.2f ms\n", ground.size(), obs.size(), ms);
  EXPECT_LT(ms, 30.0);
}
