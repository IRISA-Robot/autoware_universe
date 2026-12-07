// Copyright 2026 IRISA Robot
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

#include "autoware/motion_velocity_aeb_v2_stop_module/aeb_v2_core.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <vector>

using autoware::motion_velocity_planner::aeb_v2::AebV2Checker;
using autoware::motion_velocity_planner::aeb_v2::arc_path;
using autoware::motion_velocity_planner::aeb_v2::check_path;
using autoware::motion_velocity_planner::aeb_v2::filter_obstacles;
using autoware::motion_velocity_planner::aeb_v2::Inputs;
using autoware::motion_velocity_planner::aeb_v2::OdometryPathMode;
using autoware::motion_velocity_planner::aeb_v2::Params;
using autoware::motion_velocity_planner::aeb_v2::PathCheck;
using autoware::motion_velocity_planner::aeb_v2::Point3;
using autoware::motion_velocity_planner::aeb_v2::Pose2D;
using autoware::motion_velocity_planner::aeb_v2::resample_path;
using autoware::motion_velocity_planner::aeb_v2::zone_length;

namespace
{
// a block of points (obstacle) centred at x, y, from z0 to z1
std::vector<Point3> block(double x, double y, double z0, double z1, double size = 0.2)
{
  std::vector<Point3> out;
  for (double dx = -size / 2; dx <= size / 2 + 1e-9; dx += 0.05) {
    for (double dy = -size / 2; dy <= size / 2 + 1e-9; dy += 0.05) {
      for (double z = z0; z <= z1 + 1e-9; z += 0.05) {
        out.push_back(
          {static_cast<float>(x + dx), static_cast<float>(y + dy), static_cast<float>(z)});
      }
    }
  }
  return out;
}

std::vector<Pose2D> straight(double len)
{
  std::vector<Pose2D> p;
  for (double s = 0; s <= len + 1e-9; s += 0.5) p.push_back({s, 0, 0});
  return p;
}

// path that starts at base_link and turns left with curvature k
std::vector<Pose2D> curve(double k, double len)
{
  std::vector<Pose2D> p;
  for (double s = 0; s <= len + 1e-9; s += 0.1) {
    p.push_back({std::sin(k * s) / k, (1 - std::cos(k * s)) / k, k * s});
  }
  return p;
}

Inputs moving(double t, double v, const std::vector<Point3> * cloud)
{
  Inputs in;
  in.now = t;
  in.velocity = v;
  in.planning_path = straight(5.0);
  in.cloud = cloud;
  in.cloud_stamp = t;
  in.measured_yaw_rate = 0.0;
  in.expected_yaw_rate = 0.0;
  in.lateral_deviation = 0.0;
  return in;
}
}  // namespace

TEST(AebV2Core, ZoneLength)
{
  Params p;
  EXPECT_NEAR(zone_length(p, 0.0), 0.4, 1e-9);
  EXPECT_NEAR(zone_length(p, 1.39), 1.39 * 0.2 + 1.39 * 1.39 / 2.6 + 0.3, 1e-9);
  EXPECT_NEAR(zone_length(p, 10.0), 3.0, 1e-9);
  EXPECT_NEAR(zone_length(p, -1.0), 0.4, 1e-9);
}

TEST(AebV2Core, ResampleCutsAtReversalAndExtends)
{
  std::vector<Pose2D> in{{0, 0, 0}, {1, 0, 0}, {0.5, 0, 0}, {-1, 0, 0}};
  const auto out = resample_path(in, 2.0, 0.1);
  ASSERT_EQ(out.size(), 21U);
  for (const auto & p : out) {
    EXPECT_NEAR(p.y, 0.0, 1e-9);
    EXPECT_NEAR(p.yaw, 0.0, 1e-9);
  }
  EXPECT_NEAR(out.back().x, 2.0, 1e-6);  // straight extension, not the reverse leg
}

TEST(AebV2Core, ResampleIgnoresReverseYawConvention)
{
  // poses whose yaw points backwards (reverse path convention) but positions go forward
  std::vector<Pose2D> in{{0, 0, M_PI}, {1, 0, M_PI}, {2, 0, M_PI}};
  const auto out = resample_path(in, 1.0, 0.1);
  EXPECT_NEAR(out.back().yaw, 0.0, 1e-9);
  EXPECT_NEAR(out.back().x, 1.0, 1e-6);
}

TEST(AebV2Core, ArcCurvatureIsClamped)
{
  const auto out = arc_path(0.2, 2.0, 1.3, 1.0, 0.1);  // asks for k = 10
  EXPECT_NEAR(out.back().yaw, 1.3 * 1.0, 1e-6);
}

TEST(AebV2Core, CheckPathGeometry)
{
  Params p;
  PathCheck c;
  c.path = resample_path(straight(5), 1.0, 0.1);  // bumper area x 0.9 .. 1.9
  const auto chk = [&](const std::vector<Point3> & cloud) {
    check_path(c, filter_obstacles(cloud, p, -10, 10, -10, 10), p);
  };
  chk(block(1.5, 0.0, 0.1, 0.5));
  EXPECT_GT(c.hits, 5);
  ASSERT_TRUE(c.first_hit_travel);
  EXPECT_NEAR(*c.first_hit_travel, 0.5, 0.11);  // front face at 1.4 -> bumper travel 0.5

  chk(block(1.5, 0.55, 0.1, 0.5, 0.1));  // beside the zone (half width 0.40)
  EXPECT_EQ(c.hits, 0);
  chk(block(1.5, 0.0, -0.1, 0.08));  // speed bump: top 8 cm < min_cluster_top
  EXPECT_EQ(c.hits, 0);
  chk(block(0.5, 0.0, 0.1, 0.5));  // behind the bumper (inside the robot)
  EXPECT_EQ(c.hits, 0);
  chk(block(2.5, 0.0, 0.1, 0.5));  // beyond the zone
  EXPECT_EQ(c.hits, 0);
}

TEST(AebV2Core, LyingPersonLegsCountBecauseTheClusterIsHigh)
{
  // legs 7 cm high inside the zone, torso 30 cm high just beyond it (143041 t=35.2)
  Params p;
  PathCheck c;
  c.path = resample_path(straight(5), 0.7, 0.1);  // bumper area x 0.9 .. 1.6
  auto legs = block(1.5, 0.0, 0.05, 0.07, 0.2);
  const auto torso = block(1.85, 0.0, 0.05, 0.30, 0.4);
  check_path(c, filter_obstacles(legs, p, -10, 10, -10, 10), p);
  EXPECT_EQ(c.hits, 0);  // legs alone look like a bump
  legs.insert(legs.end(), torso.begin(), torso.end());
  check_path(c, filter_obstacles(legs, p, -10, 10, -10, 10), p);
  EXPECT_GE(c.hits, 5);  // same cluster as the torso
}

TEST(AebV2Core, WideSpeedBumpNeverCounts)
{
  Params p;
  std::vector<Point3> bump;
  for (double x = 1.0; x <= 1.4; x += 0.05) {
    for (double y = -1.0; y <= 1.0; y += 0.05) {
      bump.push_back({static_cast<float>(x), static_cast<float>(y), 0.08F});
    }
  }
  AebV2Checker chk(p);
  for (int i = 0; i < 10; ++i) EXPECT_FALSE(chk.update(moving(0.1 * i, 1.39, &bump)).stop);
}

TEST(AebV2Core, OneMetrePolePassageIsClear)
{
  Params p;
  std::vector<Point3> cloud;
  for (double x = 1.0; x <= 3.0; x += 1.0) {
    for (const double y : {-0.55, 0.55}) {
      auto b = block(x, y, 0.0, 1.0, 0.1);  // pole surface at |y| = 0.5
      cloud.insert(cloud.end(), b.begin(), b.end());
    }
  }
  AebV2Checker chk(p);
  for (int i = 0; i < 20; ++i) {
    const auto r = chk.update(moving(0.1 * i, 1.39, &cloud));
    EXPECT_FALSE(r.stop);
  }
}

TEST(AebV2Core, LyingPersonStopsAfterTwoFrames)
{
  Params p;
  p.instant_points = 100000;
  const auto person = block(1.6, 0.0, 0.0, 0.3, 0.4);
  AebV2Checker chk(p);
  auto r = chk.update(moving(0.0, 1.0, &person));
  EXPECT_FALSE(r.stop);
  EXPECT_TRUE(r.hit_this_frame);
  r = chk.update(moving(0.1, 1.0, &person));
  EXPECT_TRUE(r.stop);
  ASSERT_TRUE(r.stop_distance);
  // min(braking 1/(2*1.3)=0.38, first hit travel (1.4-0.9=0.5, 0.1 m quantised) - margin 0.1)
  EXPECT_LE(*r.stop_distance, 1.0 / 2.6 + 1e-6);
  EXPECT_GE(*r.stop_distance, 0.29);
}

TEST(AebV2Core, SameCloudIsNotCountedTwice)
{
  Params p;
  p.instant_points = 100000;
  const auto person = block(1.6, 0.0, 0.0, 0.3, 0.4);
  AebV2Checker chk(p);
  auto in = moving(0.0, 1.0, &person);
  chk.update(in);
  in.now = 0.1;  // planner cycle, same pointcloud stamp
  EXPECT_FALSE(chk.update(in).stop);
}

TEST(AebV2Core, StaleCloudDoesNotStop)
{
  Params p;
  const auto person = block(1.6, 0.0, 0.0, 0.3, 0.4);
  AebV2Checker chk(p);
  for (int i = 0; i < 5; ++i) {
    auto in = moving(1.0 + 0.1 * i, 1.0, &person);
    in.cloud_stamp = 0.1 * i;  // 1 s old
    EXPECT_FALSE(chk.update(in).stop);
  }
}

TEST(AebV2Core, HoldsWhileSlowingAndReleasesWhenClear)
{
  Params p;
  const auto wall = block(2.0, 0.0, 0.0, 1.0, 0.4);  // front face 1.8: travel 0.9
  const std::vector<Point3> empty;
  AebV2Checker chk(p);
  chk.update(moving(0.0, 1.39, &wall));
  ASSERT_TRUE(chk.update(moving(0.1, 1.39, &wall)).stop);
  // stopped: the standstill zone (0.4) alone would not see the wall any more
  EXPECT_TRUE(chk.update(moving(0.2, 0.0, &wall)).stop);
  EXPECT_TRUE(chk.update(moving(0.3, 0.0, &wall)).stop);
  // wall removed: still stopped until release_time of clear frames
  EXPECT_TRUE(chk.update(moving(0.4, 0.0, &empty)).stop);
  EXPECT_TRUE(chk.update(moving(1.2, 0.0, &empty)).stop);
  EXPECT_FALSE(chk.update(moving(1.35, 0.0, &empty)).stop);
}

// stop at 1.39 m/s for a person ~1.15 m ahead of the bumper (zone 1.32 with the default params), stand still, the person drops out
// of perception for > release_time (release), then the robot starts slowly and the person is
// seen again. Returns whether it stopped again within the first frames at 0.3 m/s.
bool stops_again_after_dropout(const Params & p, double * checked_while_stopped = nullptr)
{
  const auto person = block(2.2, 0.0, 0.0, 0.5, 0.3);  // front face 2.05: travel 1.15
  const std::vector<Point3> empty;
  AebV2Checker chk(p);
  double t = 0.0;
  chk.update(moving(t, 1.39, &person));
  t += 0.1;
  if (!chk.update(moving(t, 1.39, &person)).stop) return false;
  for (int k = 0; k < 10; ++k) {  // standing in front of it
    t += 0.1;
    const auto r = chk.update(moving(t, 0.0, &person));
    if (checked_while_stopped) *checked_while_stopped = r.checked_length;
  }
  for (int k = 0; k < 12; ++k) {  // dropped out of perception 1.2 s: released
    t += 0.1;
    chk.update(moving(t, 0.0, &empty));
  }
  // starts again at 0.3 m/s (zone for that speed: 0.4 < 1.15)
  double x = 2.2;
  for (int k = 0; k < 3; ++k) {
    t += 0.1;
    x -= 0.03;
    const auto seen = block(x, 0.0, 0.0, 0.5, 0.3);
    if (chk.update(moving(t, 0.3, &seen)).stop) return true;
  }
  return false;
}

TEST(AebV2Core, ShortDropoutAfterReleaseStopsAgainRightAway)
{
  Params p;
  double checked = 0.0;
  EXPECT_TRUE(stops_again_after_dropout(p, &checked));
  EXPECT_GT(checked, 1.3);  // the state shows the latched zone, not the standstill 0.4
}

TEST(AebV2Core, WithoutReleaseMemoryTheDropoutLetsTheRobotGo)
{
  Params p;
  p.release_memory_time = 0.0;
  EXPECT_FALSE(stops_again_after_dropout(p));
}

TEST(AebV2Core, ReleaseMemoryEndsAfterDrivingThroughIt)
{
  Params p;
  const auto wall = block(2.0, 0.0, 0.0, 1.0, 0.4);
  const std::vector<Point3> empty;
  AebV2Checker chk(p);
  chk.update(moving(0.0, 1.39, &wall));
  ASSERT_TRUE(chk.update(moving(0.1, 1.39, &wall)).stop);
  double t = 0.1;
  for (int k = 0; k < 12; ++k) chk.update(moving(t += 0.1, 0.0, &empty));
  ASSERT_FALSE(chk.update(moving(t += 0.1, 0.0, &empty)).stop);
  const double latched = chk.update(moving(t += 0.1, 0.0, &empty)).checked_length;
  EXPECT_GT(latched, 1.0);
  // drive 0.5 m/s for 1 s: 0.5 m of the latched zone is used up
  double checked = latched;
  for (int k = 0; k < 10; ++k) checked = chk.update(moving(t += 0.1, 0.5, &empty)).checked_length;
  EXPECT_NEAR(checked, latched - 0.5, 0.06);
  // once the rest is shorter than the zone for the speed, the speed zone is used again
  for (int k = 0; k < 10; ++k) checked = chk.update(moving(t += 0.1, 0.5, &empty)).checked_length;
  EXPECT_DOUBLE_EQ(checked, zone_length(p, 0.5));
  // memory times out (release_memory_time) even when standing
  for (int k = 0; k < 60; ++k) checked = chk.update(moving(t += 0.1, 0.0, &empty)).checked_length;
  EXPECT_DOUBLE_EQ(checked, p.min_length);
}

// standing still, a person falls 0.3 m in front of the bumper (inside the 0.4 standstill zone),
// then shifts to 0.7 m (outside it). Returns whether AEB still stops 2 s later.
bool holds_shifting_person(const Params & p, double * checked = nullptr)
{
  const auto close = block(0.9 + 0.3 + 0.1, 0.0, 0.0, 0.4, 0.2);    // front face 1.2
  const auto shifted = block(0.9 + 0.7 + 0.1, 0.0, 0.0, 0.4, 0.2);  // front face 1.6
  AebV2Checker chk(p);
  double t = 0.0;
  chk.update(moving(t, 0.0, &close));
  if (!chk.update(moving(t += 0.1, 0.0, &close)).stop) return false;
  chk.update(moving(t += 0.1, 0.0, &close));
  bool stop = false;
  for (int k = 0; k < 20; ++k) {
    const auto r = chk.update(moving(t += 0.1, 0.0, &shifted));
    stop = r.stop;
    if (checked) *checked = r.checked_length;
  }
  return stop;
}

TEST(AebV2Core, StoppedZoneFollowsTheNearestHit)
{
  Params p;
  double checked = 0.0;
  EXPECT_TRUE(holds_shifting_person(p, &checked));
  EXPECT_GT(checked, 0.75);  // ~0.3 + hold_margin, not the 0.4 standstill zone
  EXPECT_LE(checked, p.max_length);
}

TEST(AebV2Core, WithoutHoldMarginTheShiftedPersonIsReleased)
{
  Params p;
  p.hold_margin = 0.0;
  EXPECT_FALSE(holds_shifting_person(p));
}

TEST(AebV2Core, HoldZoneIsCappedAtMaxLength)
{
  Params p;
  p.hold_margin = 100.0;
  double checked = 0.0;
  EXPECT_TRUE(holds_shifting_person(p, &checked));
  EXPECT_DOUBLE_EQ(checked, p.max_length);
}

TEST(AebV2Core, NarrowPassageTurningAwayDoesNotStopUnlessFault)
{
  // robot body points right of the passage, the plan / MPC curve left. Obstacles stand
  // straight ahead of the current heading, which a pure odometry arc would hit.
  Params p;
  const auto obstacles = block(1.8, 0.0, 0.0, 0.8, 0.3);
  const auto left_curve = curve(1.0, 3.0);
  {
    AebV2Checker chk(p);
    for (int i = 0; i < 10; ++i) {
      auto in = moving(0.1 * i, 1.0, &obstacles);
      in.planning_path = left_curve;
      in.mpc_path = left_curve;
      in.measured_yaw_rate = 0.0;  // still going straight this instant
      in.expected_yaw_rate = 0.1;  // small mismatch, under the fault threshold
      EXPECT_FALSE(chk.update(in).stop) << i;
    }
  }
  {
    // ALWAYS mode = Autoware AEB style: the straight IMU arc stops the robot
    p.odometry_path_mode = OdometryPathMode::ALWAYS;
    AebV2Checker chk(p);
    bool stopped = false;
    for (int i = 0; i < 10; ++i) {
      auto in = moving(0.1 * i, 1.0, &obstacles);
      in.planning_path = left_curve;
      in.mpc_path = left_curve;
      stopped |= chk.update(in).stop;
    }
    EXPECT_TRUE(stopped);
  }
  {
    // fault: the command asks for 0.8 rad/s left but the robot does not turn
    p.odometry_path_mode = OdometryPathMode::GATED;
    AebV2Checker chk(p);
    bool stopped = false;
    for (int i = 0; i < 10; ++i) {
      auto in = moving(0.1 * i, 1.0, &obstacles);
      in.planning_path = left_curve;
      in.mpc_path = left_curve;
      in.measured_yaw_rate = 0.0;
      in.expected_yaw_rate = 0.8;
      const auto r = chk.update(in);
      if (i < 3) {
        EXPECT_FALSE(r.fault_gate) << i;  // needs fault_duration (0.3 s)
      }
      stopped |= r.stop;
    }
    EXPECT_TRUE(stopped);
  }
}

TEST(AebV2Core, LateralDeviationOpensTheGate)
{
  Params p;
  AebV2Checker chk(p);
  const std::vector<Point3> empty;
  bool gate = false;
  for (int i = 0; i < 6; ++i) {
    auto in = moving(0.1 * i, 0.8, &empty);
    in.lateral_deviation = 0.7;
    gate = chk.update(in).fault_gate;
  }
  EXPECT_TRUE(gate);
  // and it is held for fault_hold_time after the deviation is gone
  auto in = moving(1.0, 0.8, &empty);
  EXPECT_TRUE(chk.update(in).fault_gate);
  in = moving(3.0, 0.8, &empty);
  EXPECT_FALSE(chk.update(in).fault_gate);
}

TEST(AebV2Core, OnlyMpcSeesTheObstacle)
{
  // planning path straight, MPC predicts a right drift into a crate
  Params p;
  const auto crate = block(1.6, -0.6, 0.0, 0.5, 0.3);
  AebV2Checker chk(p);
  bool stopped = false;
  for (int i = 0; i < 3; ++i) {
    auto in = moving(0.1 * i, 1.0, &crate);
    in.mpc_path = curve(-0.8, 3.0);
    stopped |= chk.update(in).stop;
  }
  EXPECT_TRUE(stopped);
}

TEST(AebV2Core, RealisticCloudIsFast)
{
  Params p;
  p.odometry_path_mode = OdometryPathMode::ALWAYS;
  std::vector<Point3> cloud;
  for (int i = 0; i < 80000; ++i) {
    cloud.push_back(
      {static_cast<float>((i % 400) * 0.05 - 10), static_cast<float>((i / 400) * 0.05 - 5),
       static_cast<float>((i % 7) * 0.2)});
  }
  AebV2Checker chk(p);
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < 10; ++i) {
    auto in = moving(0.1 * i, 1.39, &cloud);
    in.mpc_path = curve(0.5, 3.0);
    chk.update(in);
  }
  const double ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 10;
  EXPECT_LT(ms, 10.0);
  std::printf("update with 80k points: %.2f ms\n", ms);
}

// Standing next to people / a wall: ~20k returns packed in a few cells right in front of the
// robot (the replay of the fallen bags took 150 ms here with point based clustering).
TEST(AebV2Core, DenseCloudNearTheRobotIsFast)
{
  Params p;
  p.odometry_path_mode = OdometryPathMode::ALWAYS;
  std::vector<Point3> cloud;
  for (int i = 0; i < 20000; ++i) {
    cloud.push_back(
      {static_cast<float>(1.0 + (i % 40) * 0.02), static_cast<float>(-1.0 + ((i / 40) % 100) * 0.02),
       static_cast<float>(0.05 + (i / 4000) * 0.3)});
  }
  AebV2Checker chk(p);
  const auto t0 = std::chrono::steady_clock::now();
  autoware::motion_velocity_planner::aeb_v2::Result r;
  for (int i = 0; i < 10; ++i) {
    auto in = moving(0.1 * i, 1.39, &cloud);
    in.mpc_path = curve(0.5, 3.0);
    r = chk.update(in);
  }
  const double ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 10;
  EXPECT_TRUE(r.stop);
  EXPECT_LT(ms, 10.0);
  std::printf("update with 20k dense points in front: %.2f ms\n", ms);
}

TEST(AebV2Core, TwoOfThreeFramesTrigger)
{
  Params p;
  p.instant_points = 100000;
  const auto person = block(1.6, 0.0, 0.0, 0.3, 0.4);
  const std::vector<Point3> empty;
  AebV2Checker chk(p);
  EXPECT_FALSE(chk.update(moving(0.0, 1.0, &person)).stop);
  EXPECT_FALSE(chk.update(moving(0.1, 1.0, &empty)).stop);  // detection dropped one frame
  EXPECT_TRUE(chk.update(moving(0.2, 1.0, &person)).stop);
}

TEST(AebV2Core, HitsFarApartDoNotTrigger)
{
  Params p;
  p.instant_points = 100000;
  const auto person = block(1.6, 0.0, 0.0, 0.3, 0.4);
  const std::vector<Point3> empty;
  AebV2Checker chk(p);
  EXPECT_FALSE(chk.update(moving(0.0, 1.0, &person)).stop);
  EXPECT_FALSE(chk.update(moving(0.1, 1.0, &empty)).stop);
  EXPECT_FALSE(chk.update(moving(0.2, 1.0, &empty)).stop);
  EXPECT_FALSE(chk.update(moving(0.3, 1.0, &person)).stop);
}

TEST(AebV2Core, ManyPointsTriggerOnOneFrame)
{
  Params p;
  const auto wall = block(1.6, 0.0, 0.0, 1.0, 0.6);  // hundreds of points
  AebV2Checker chk(p);
  const auto r = chk.update(moving(0.0, 1.0, &wall));
  EXPECT_TRUE(r.stop);
  EXPECT_NE(r.reason.find("points"), std::string::npos);
}
