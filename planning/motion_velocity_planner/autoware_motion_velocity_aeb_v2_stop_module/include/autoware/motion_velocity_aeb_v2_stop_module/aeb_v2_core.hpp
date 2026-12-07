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

#ifndef AUTOWARE__MOTION_VELOCITY_AEB_V2_STOP_MODULE__AEB_V2_CORE_HPP_
#define AUTOWARE__MOTION_VELOCITY_AEB_V2_STOP_MODULE__AEB_V2_CORE_HPP_

// AEB v2: short-range collision check in front of the robot on up to three paths
//   1. the MPC predicted trajectory   (where the controller is actually steering to)
//   2. the planning trajectory        (backstop when MPC is missing or stale)
//   3. an odometry + IMU arc          (only while the real motion disagrees with the command)
// The zone is the area swept by the front bumper while base_link travels
//   L = max(min_length, v * t_latency + v^2 / (2 * a_brake) + margin)
// along each path. Everything here is ROS free: all coordinates are base_link (x forward,
// y left), times are seconds.
//
// Obstacle points come with z = height above the LOCAL ground (the caller subtracts it; see
// the low obstacle filter's ground estimate). A point counts from min_height (low, so the legs
// of a lying person count) but only when its cluster reaches min_cluster_top (so a speed bump
// or ground noise, whose top stays low, never counts).

#include <optional>
#include <string>
#include <vector>

namespace autoware::motion_velocity_planner::aeb_v2
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Point3
{
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
};

struct Point2
{
  double x{0.0};
  double y{0.0};
};

enum class OdometryPathMode { OFF, GATED, ALWAYS };

struct Params
{
  // vehicle
  double front_offset{0.9};   // base_link -> front bumper [m]
  double half_width{0.35};    // [m]
  double lateral_margin{0.05};  // added on each side [m]
  double max_curvature{1.3};  // clamp of the odometry arc curvature [1/m]
  // zone length
  double t_latency{0.2};    // [s]
  double a_brake{1.3};      // [m/s^2] conservative real deceleration
  double length_margin{0.3};  // [m]
  double min_length{0.4};   // [m] zone length at standstill / low speed
  double max_length{3.0};   // [m]
  double path_step{0.1};    // resampling step of every path [m]
  // obstacle points (z = height above the local ground)
  double min_height{0.05};
  double min_cluster_top{0.12};
  double max_height{2.0};
  double cluster_tolerance{0.3};   // [m] xy
  double cluster_margin{1.0};      // [m] clusters are built this far around the zones
  int min_points{5};
  // decision
  int on_frames{2};           // frames with a hit ...
  int window_frames{3};       // ... among the last window_frames pointcloud frames
  int instant_points{50};     // a single frame with at least this many points is enough
  double release_time{1.0};   // [s] of clear frames before releasing
  // after a release the latched zone is kept for this long, shortened by the distance driven
  // since, so an obstacle that only dropped out of perception for a moment stops the robot again
  // right away instead of once it is fast enough for the speed zone to reach it (0 disables)
  double release_memory_time{5.0};  // [s]
  // while stopping the checked zone reaches at least this far beyond the nearest hit (capped at
  // max_length), so an obstacle that moves a little (a fallen person shifting) stays in it even
  // when the speed zone is only min_length
  double hold_margin{0.5};  // [m]
  double cloud_timeout{0.5};  // [s] older clouds are not used
  double path_timeout{0.5};   // [s] older MPC predictions are not used
  double min_speed{0.05};     // [m/s] below this the speed is treated as 0
  // stop point
  double stop_decel{1.3};     // [m/s^2] deceleration used to place the stop point
  double stop_margin{0.1};    // [m] distance kept to the first hit
  double min_stop_distance{0.05};  // [m] ahead of base_link (keeps the factor distance >= 0)
  // odometry / IMU arc
  OdometryPathMode odometry_path_mode{OdometryPathMode::GATED};
  double yaw_rate_error_th{0.3};    // [rad/s] |imu - expected from command|
  double lateral_deviation_th{0.5};  // [m] ego to planning trajectory
  double fault_duration{0.3};       // [s] the error must last this long
  double fault_hold_time{2.0};      // [s] the arc stays checked after the error ends
};

struct Inputs
{
  double now{0.0};
  double velocity{0.0};  // ego longitudinal speed [m/s]
  std::optional<double> measured_yaw_rate{};  // IMU [rad/s]
  std::optional<double> expected_yaw_rate{};  // from the control command [rad/s]
  std::optional<double> lateral_deviation{};  // ego to planning trajectory [m]
  std::vector<Pose2D> planning_path{};        // base_link, from the nearest point onward
  std::optional<std::vector<Pose2D>> mpc_path{};  // base_link, already checked for staleness
  const std::vector<Point3> * cloud{nullptr};     // base_link x, y; z = height above ground
  double cloud_stamp{-1.0};
};

struct PathCheck
{
  std::string name;
  bool used{false};
  std::vector<Pose2D> path;       // resampled base_link poses, travel 0 .. zone length
  std::vector<Point2> polygon;    // swept bumper area for display
  int hits{0};
  std::optional<double> first_hit_travel{};  // base_link travel when the bumper reaches it
  std::optional<Point2> first_hit_point{};
};

struct Result
{
  bool stop{false};
  bool new_cloud{false};
  bool cloud_fresh{false};
  bool hit_this_frame{false};
  bool fault_gate{false};
  double zone_length{0.0};     // zone for the current speed
  double checked_length{0.0};  // zone actually checked (>= zone_length while stopping / after release)
  std::vector<PathCheck> checks;
  std::optional<double> stop_distance{};  // base_link travel to the stop point (>= min_stop_distance)
  std::optional<Point2> stop_obstacle{};  // base_link position of the hit that caused the stop
  int valid_points{0};  // obstacle points that passed the height / cluster rule near the zones
  std::string reason;
};

double zone_length(const Params & p, double velocity);

// Resample a base_link path every `step`, stop at the first direction reversal and extend it
// straight (last heading) so it is at least `length` long. Empty input gives a straight path.
std::vector<Pose2D> resample_path(const std::vector<Pose2D> & in, double length, double step);

// Constant speed / yaw rate arc from base_link.
std::vector<Pose2D> arc_path(
  double velocity, double yaw_rate, double max_curvature, double length, double step);

// Outline of the area the front bumper sweeps along `path` (travel 0 .. length).
std::vector<Point2> swept_polygon(
  const std::vector<Pose2D> & path, double front_offset, double half_width);

// Count cloud points inside the swept area. Fills hits, first_hit_travel, first_hit_point.
// `cloud` must already be filtered (see filter_obstacles); no height test is done here.
void check_path(
  PathCheck & check, const std::vector<Point3> & cloud, const Params & p);

// Points of `cloud` (z = height above ground) inside [min_x, max_x] x [min_y, max_y] with
// min_height <= z <= max_height whose xy cluster (cluster_tolerance) reaches min_cluster_top.
std::vector<Point3> filter_obstacles(
  const std::vector<Point3> & cloud, const Params & p, double min_x, double max_x, double min_y,
  double max_y);

class AebV2Checker
{
public:
  explicit AebV2Checker(const Params & params) : params_(params) {}
  void set_params(const Params & params) { params_ = params; }
  const Params & params() const { return params_; }
  Result update(const Inputs & in);
  void reset();

private:
  bool update_fault_gate(const Inputs & in);

  Params params_;
  double last_cloud_stamp_{-1.0};
  std::vector<int> recent_hits_;  // hit flags of the last window_frames frames
  bool stopping_{false};
  double latched_length_{0.0};
  double memory_length_{0.0};  // remaining latched zone after a release (base_link travel)
  double memory_until_{-1.0};
  double memory_last_now_{-1.0};
  double last_hit_time_{-1.0};
  std::optional<double> fault_since_{};
  double fault_until_{-1.0};
  std::optional<Point2> last_obstacle_{};
};

}  // namespace autoware::motion_velocity_planner::aeb_v2

#endif  // AUTOWARE__MOTION_VELOCITY_AEB_V2_STOP_MODULE__AEB_V2_CORE_HPP_
