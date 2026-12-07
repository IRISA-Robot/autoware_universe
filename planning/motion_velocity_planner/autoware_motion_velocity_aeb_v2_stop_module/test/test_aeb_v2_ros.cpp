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

#include "autoware/motion_velocity_aeb_v2_stop_module/aeb_v2_ros.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using autoware::motion_velocity_planner::aeb_v2::trajectory_to_base_link;
using autoware_planning_msgs::msg::TrajectoryPoint;

namespace
{
std::vector<TrajectoryPoint> line_x(double x0, double y, double x1)
{
  std::vector<TrajectoryPoint> pts;
  for (double x = x0; x <= x1 + 1e-9; x += 0.5) {
    TrajectoryPoint p;
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.orientation.w = 1.0;
    pts.push_back(p);
  }
  return pts;
}
geometry_msgs::msg::Pose ego(double x, double y, double yaw)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation.z = std::sin(yaw / 2);
  p.orientation.w = std::cos(yaw / 2);
  return p;
}
}  // namespace

TEST(AebV2Ros, PathStartingAheadIsConnectedToEgo)
{
  // MPC prediction starting 0.5 m ahead of ego
  double lat = 99.0;
  const auto out = trajectory_to_base_link(line_x(10.5, 0.0, 14.0), 0, ego(10.0, 0.0, 0.0), 3.0, &lat);
  ASSERT_GE(out.size(), 2U);
  EXPECT_NEAR(out[0].x, 0.0, 1e-9);
  EXPECT_NEAR(out[1].x, 0.5, 1e-9);
  EXPECT_NEAR(lat, 0.0, 1e-9);  // not 0.5: the gap ahead is not a lateral deviation
}

TEST(AebV2Ros, ProjectionAndSignedLateralDeviation)
{
  double lat = 0.0;
  // trajectory 0.3 m to the left of ego, ego in the middle of segment [10, 10.5]
  const auto out = trajectory_to_base_link(line_x(0.0, 0.3, 20.0), 20, ego(10.2, 0.0, 0.0), 2.0, &lat);
  ASSERT_GE(out.size(), 2U);
  EXPECT_NEAR(out[0].x, 0.0, 1e-9);
  EXPECT_NEAR(out[0].y, 0.3, 1e-9);
  EXPECT_NEAR(lat, 0.3, 1e-9);
  // travel limited to ~max_length
  EXPECT_LT(out.back().x, 3.0);
}

TEST(AebV2Ros, EgoRotatedFrame)
{
  // ego heading +90 deg, trajectory along +y in map = +x in base_link
  std::vector<TrajectoryPoint> pts;
  for (double y = 0; y <= 5; y += 0.5) {
    TrajectoryPoint p;
    p.pose.position.y = y;
    p.pose.orientation.z = std::sin(M_PI / 4);
    p.pose.orientation.w = std::cos(M_PI / 4);
    pts.push_back(p);
  }
  const auto out = trajectory_to_base_link(pts, 2, ego(0.0, 1.2, M_PI / 2), 2.0);
  ASSERT_GE(out.size(), 2U);
  EXPECT_NEAR(out[0].x, 0.0, 1e-6);
  EXPECT_NEAR(out[0].y, 0.0, 1e-6);
  EXPECT_NEAR(out[1].x, 0.3, 1e-6);
  EXPECT_NEAR(out[1].y, 0.0, 1e-6);
}
