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

#ifndef AUTOWARE__FRENET_SHIFT_PLANNER__FRENET_SHIFT_PLANNER_NODE_HPP_
#define AUTOWARE__FRENET_SHIFT_PLANNER__FRENET_SHIFT_PLANNER_NODE_HPP_

#include <autoware/route_handler/route_handler.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/path.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace autoware::frenet_shift_planner
{

struct Params
{
  double lookahead_m{15.0};
  double max_offset_m{2.0};
  double offset_step_m{0.1};
  std::vector<double> lengths_m{1.5, 2.5, 4.0, 6.0};
  double max_curvature{1.2};
  double max_lateral_accel{0.5};
  double max_heading_rad{0.6};
  double margin_m{0.2};
  double narrow_margin_m{0.12};
  double hold_margin_m{0.15};  // the shift in hand stays clear down to this margin (new ones need margin_m)
  double wall_margin_m{0.0};
  double stop_gap_m{0.5};
  double stop_decel{0.8};
  double w_offset{1.0};
  double w_change{0.5};
  double w_length{1.0};
  double commit_dist_m{8.0};
  double w_side_flip{3.0};
  double switch_margin{0.3};
  double disable_tag_ramp_m{3.0};
  double crossing_max_lookahead_m{60.0};
  double back_length_m{5.0};
  double side_release_push_m{0.15};
    double side_release_time_s{0.5};  // ... for this long on end (not object noise)  // cheapest clear shift on the committed side this much further out: side released
    double replan_deviation_m{0.3};  // robot further than this from the last plan: shifts start at the robot
    double tracking_lag_m{0.6};  // clearance also checked on a path that closes on the plan from the robot over this [m]; 0: off
  double grid_resolution{0.1};
  bool use_pointcloud{true};  // false: objects only (the obstacle_segmentation cloud is not read)
  double points_min_z{0.05};
  double points_max_z{1.5};
  double pointcloud_timeout_sec{1.0};
  double objects_timeout_sec{1.0};
  bool enable_reverse{true};  // false: a backward path is passed through unshifted (as before)
};

/// Obstacle points of the latest pointcloud, rasterised in the map frame around the robot.
// Obstacle points around the robot in map, deduplicated on a fine voxel and bucketed for lookup:
// the footprint test measures the exact distance to every point near it (a plain occupancy grid
// grew the obstacles by up to a cell: a 0.2 m margin was 0.25-0.3 m, sim 2026-12-11).
struct PointsGrid
{
  double x0{0.0};
  double y0{0.0};
  double bucket{0.5};
  int width{0};
  int height{0};
  std::vector<std::vector<std::pair<float, float>>> buckets;
  rclcpp::Time stamp;
  template <class F>
  bool any_in(const double xmin, const double ymin, const double xmax, const double ymax, F && f) const
  {
    const int c0 = std::max(0, static_cast<int>(std::floor((xmin - x0) / bucket)));
    const int r0 = std::max(0, static_cast<int>(std::floor((ymin - y0) / bucket)));
    const int c1 = std::min(width - 1, static_cast<int>(std::floor((xmax - x0) / bucket)));
    const int r1 = std::min(height - 1, static_cast<int>(std::floor((ymax - y0) / bucket)));
    for (int r = r0; r <= r1; ++r) {
      for (int c = c0; c <= c1; ++c) {
        for (const auto & q : buckets[static_cast<size_t>(r) * width + c]) {
          if (f(q.first, q.second)) {
            return true;
          }
        }
      }
    }
    return false;
  }
};

/// [WALL-RASTER 2026-12-17] The lanelet walls on a grid, for the "inside the lane" test of the
/// footprint outline (thousands of polygon tests a cycle, most of the cycle time on a crossing).
/// A cell that no polygon edge crosses is wholly inside or wholly outside every polygon, so the
/// answer at its centre holds for every point in it -- it is asked once and kept.  Cells an edge
/// crosses (with their neighbours) and points off the grid are asked of the polygons, as before:
/// the answers are exactly those of the polygon test.
struct WallRaster
{
  static constexpr uint8_t kUnknown = 0;
  static constexpr uint8_t kIn = 1;
  static constexpr uint8_t kOut = 2;
  static constexpr uint8_t kEdge = 3;
  std::vector<int64_t> ids;  // the lanelets it was built for (sorted)
  double cx{0.0};            // window centre (robot when built)
  double cy{0.0};
  double half{0.0};  // window half size [m]
  double x0{0.0};
  double y0{0.0};
  double res{0.05};
  int width{0};
  int height{0};
  std::vector<uint8_t> cells;
};

class FrenetShiftPlannerNode : public rclcpp::Node
{
public:
  explicit FrenetShiftPlannerNode(const rclcpp::NodeOptions & options);

private:
  using Path = autoware_planning_msgs::msg::Path;
  using Trajectory = autoware_planning_msgs::msg::Trajectory;
  using TrajectoryPoint = autoware_planning_msgs::msg::TrajectoryPoint;

  void on_path(const Path::ConstSharedPtr msg);
  void on_pointcloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  /// The path as a trajectory, every pose shifted sideways by `offset` [m, left positive].
  Trajectory pass_through(const Path & path, double offset) const;
  void reset_state();
  void publish_debug(const Trajectory & traj, bool free, std::optional<geometry_msgs::msg::Pose> stop);

  Params p_;
  double vehicle_width_m_{0.7};
  double base_to_front_m_{0.9};
  double base_to_rear_m_{0.3};

  // frenet state (kept between cycles: hysteresis only, the path is replanned every cycle)
  double target_d_{0.0};
  struct PlanPoint
  {
    double x, y, d, dd;  // reference path point and the chosen shift (offset, slope) at it
  };
  std::vector<PlanPoint> prev_plan_;
  int side_{0};
  std::optional<rclcpp::Time> pushed_since_;
  bool on_crossing_{false};
  int last_dir_{1};  // travel direction of the last path: +1 forward, -1 backward
  bool locked_logged_{false};
  bool blocked_logged_{false};

  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr objects_;
  rclcpp::Time objects_at_;
  std::shared_ptr<PointsGrid> grid_;
  WallRaster wall_raster_;

  autoware::route_handler::RouteHandler route_handler_;
  bool map_ready_{false};
  autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr route_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<Path>::SharedPtr sub_path_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr sub_objects_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pointcloud_;
  rclcpp::Subscription<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr sub_map_;
  rclcpp::Subscription<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr sub_route_;
  rclcpp::Publisher<Trajectory>::SharedPtr pub_traj_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_debug_;
};

}  // namespace autoware::frenet_shift_planner

#endif  // AUTOWARE__FRENET_SHIFT_PLANNER__FRENET_SHIFT_PLANNER_NODE_HPP_
