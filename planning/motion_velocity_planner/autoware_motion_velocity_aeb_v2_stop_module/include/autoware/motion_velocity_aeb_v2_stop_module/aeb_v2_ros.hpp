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

#ifndef AUTOWARE__MOTION_VELOCITY_AEB_V2_STOP_MODULE__AEB_V2_ROS_HPP_
#define AUTOWARE__MOTION_VELOCITY_AEB_V2_STOP_MODULE__AEB_V2_ROS_HPP_

// ROS helpers shared by the motion_velocity_planner plugin and the standalone check node.

#include "autoware/motion_velocity_aeb_v2_stop_module/aeb_v2_core.hpp"

#include <autoware/low_obstacle_filter/low_obstacle_filter.hpp>

#include <rclcpp/rclcpp.hpp>

#include <autoware_planning_msgs/msg/trajectory_point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace autoware::motion_velocity_planner::aeb_v2
{

inline double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// Declares (if needed) and reads every "<ns>.*" parameter.
Params load_params(rclcpp::Node & node, const std::string & ns);
// Applies changed "<ns>.*" parameters. Returns false (and leaves `p` untouched) if invalid.
bool update_params(
  const std::vector<rclcpp::Parameter> & parameters, const std::string & ns, Params & p);

// Map-frame trajectory -> base_link path that starts at the projection of ego on the
// trajectory. `seg_idx` is the ego segment. `lateral_deviation` gets the signed distance of
// ego from the trajectory. Points further than `max_length` of travel are dropped.
std::vector<Pose2D> trajectory_to_base_link(
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & points, size_t seg_idx,
  const geometry_msgs::msg::Pose & ego_pose, double max_length,
  double * lateral_deviation = nullptr);

// Local ground estimate (low obstacle filter) for the area AEB v2 looks at.
autoware::low_obstacle_filter::Params load_ground_params(rclcpp::Node & node, const std::string & ns);

// z of every obstacle point -> height above the local ground built from `ground_source`
// (every point of the same scan, ground included; same frame as `obstacles`).
void to_height_above_ground(
  std::vector<Point3> & obstacles, const std::vector<Point3> & ground_source,
  autoware::low_obstacle_filter::LowObstacleFilter & ground);

// x, y, z of a PointCloud2 (no transform). Non finite points are skipped.
std::vector<Point3> cloud_to_points(const sensor_msgs::msg::PointCloud2 & msg);

// Polygons of every used check (+ the first hit) in `frame`; `origin` places base_link in
// that frame (identity for frame = base_link).
visualization_msgs::msg::MarkerArray make_markers(
  const Result & result, const Params & p, const std::string & frame,
  const geometry_msgs::msg::Pose & origin, const rclcpp::Time & stamp);

// One line summary for the state topic / logs.
std::string summary(const Result & result);

}  // namespace autoware::motion_velocity_planner::aeb_v2

#endif  // AUTOWARE__MOTION_VELOCITY_AEB_V2_STOP_MODULE__AEB_V2_ROS_HPP_
