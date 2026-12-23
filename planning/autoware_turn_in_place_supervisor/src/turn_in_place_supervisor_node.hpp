// Copyright 2026 azzamwildan462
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

#ifndef TURN_IN_PLACE_SUPERVISOR_NODE_HPP_
#define TURN_IN_PLACE_SUPERVISOR_NODE_HPP_

#include "autoware/turn_in_place_supervisor/decision.hpp"
#include "autoware/turn_in_place_supervisor/geometry.hpp"

#include <autoware/route_handler/route_handler.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_active_route_window_msgs/msg/active_route_window.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_internal_planning_msgs/msg/velocity_limit.hpp>
#include <autoware_internal_planning_msgs/msg/velocity_limit_clear_command.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_turn_in_place_msgs/msg/reverse_to_turn_spot_request.hpp>
#include <autoware_turn_in_place_msgs/msg/turn_in_place_command.hpp>
#include <autoware_turn_in_place_msgs/msg/turn_in_place_status.hpp>
#include <autoware_turn_in_place_msgs/msg/turn_in_place_supervisor_state.hpp>
#include <autoware_turn_in_place_msgs/msg/turnaround_request.hpp>
#include <autoware_turn_in_place_msgs/msg/turnaround_status.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::turn_in_place_supervisor
{

/// Watches (10 Hz by default) whether the robot faces the way its route runs.  When it does not
/// (|yaw error| above trigger_angle for trigger_confirm_sec), it holds the robot with a zero
/// velocity limit -- from the very first cycle, also before the robot is engaged -- picks a
/// direction whose sweep stays inside the road lanelets and is free of obstacles (no-ground
/// pointcloud cropped around the robot), asks the executor to spin the robot in place, and hands
/// back after a short cooldown.  When the road is too narrow to spin, it has reverse_lane_follow
/// back the robot up along the route (towards the goal) to the first spot wide enough, or all
/// the way to the goal when there is none.  See README.md.
class TurnInPlaceSupervisorNode : public rclcpp::Node
{
public:
  explicit TurnInPlaceSupervisorNode(const rclcpp::NodeOptions & options);

private:
  using ActiveRouteWindow = autoware_active_route_window_msgs::msg::ActiveRouteWindow;
  using OperationModeState = autoware_adapi_v1_msgs::msg::OperationModeState;
  using VelocityLimit = autoware_internal_planning_msgs::msg::VelocityLimit;
  using VelocityLimitClearCommand = autoware_internal_planning_msgs::msg::VelocityLimitClearCommand;
  using LaneletMapBin = autoware_map_msgs::msg::LaneletMapBin;
  using LaneletRoute = autoware_planning_msgs::msg::LaneletRoute;
  using ReverseToTurnSpotRequest = autoware_turn_in_place_msgs::msg::ReverseToTurnSpotRequest;
  using TurnInPlaceCommand = autoware_turn_in_place_msgs::msg::TurnInPlaceCommand;
  using TurnInPlaceStatus = autoware_turn_in_place_msgs::msg::TurnInPlaceStatus;
  using TurnInPlaceSupervisorState = autoware_turn_in_place_msgs::msg::TurnInPlaceSupervisorState;
  using TurnaroundRequest = autoware_turn_in_place_msgs::msg::TurnaroundRequest;
  using TurnaroundStatus = autoware_turn_in_place_msgs::msg::TurnaroundStatus;

  // A road lanelet's polygon in the map frame, with its bounding box for cheap culling.
  struct RoadPolygon
  {
    Polygon2d points;
    double min_x{0.0};
    double max_x{0.0};
    double min_y{0.0};
    double max_y{0.0};
    int64_t id{0};  // lanelet id (crossing polygons: for the log)
  };

  // [REVERSE-DIRECT 2026-12-23] Backing up to the goal instead of turning.
  struct ReverseDirectCheck
  {
    bool goal_behind{false};      // the goal is on the route ahead of base_link
    double distance{0.0};         // [m] route length from base_link to the goal
    bool touches_crossing{false};
    int64_t crossing_id{0};       // the first crossing lanelet the back-up touches
  };

  struct TurnSpot
  {
    geometry_msgs::msg::Pose pose;       // where the robot should end up (route centreline)
    geometry_msgs::msg::Pose stop_pose;  // what the back-up is asked to stop at (a little past
                                         // pose: the longitudinal controller stops short)
    double distance{0.0};                // [m] along the route from ego to pose
  };

  void on_timer();
  std::optional<double> route_heading_at_ego();
  std::optional<std::vector<Point2d>> obstacle_points_around_rotation_centre();
  void build_road_polygons();
  static std::vector<Polygon2d> polygons_near(
    const std::vector<RoadPolygon> & polygons, double x, double y, double radius);
  std::vector<Polygon2d> road_area_near(double x, double y, double radius) const;
  std::vector<Polygon2d> no_turn_area_near(double x, double y, double radius) const;
  std::vector<Polygon2d> to_body_frame(const std::vector<Polygon2d> & polygons) const;
  std::optional<TurnSpot> search_turn_spot();
  ReverseDirectCheck check_reverse_direct();
  void publish_hold(bool hold);
  void publish_reverse_request(const DecisionOutput & out);
  // [K-TURN 2026-12-21]
  std::optional<geometry_msgs::msg::Pose> turnaround_goal(double route_yaw);
  void publish_turnaround_request(const DecisionOutput & out);
  /// Puts the controller's k-turn profile in force while `want`, and the values it replaced
  /// back afterwards.  Returns whether the profile is in force (true at once with none set).
  bool update_controller_profile(bool want);
  void restore_controller_profile(const std::vector<rclcpp::Parameter> & values, const char * why);
  void publish_markers(const DecisionInput & in, const DecisionOutput & out);
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat);
  geometry_msgs::msg::Point rotation_centre_in_map() const;

  // parameters
  DecisionParams decision_params_;
  double decision_rate_hz_{10.0};
  double sweep_margin_{0.2};
  double road_margin_{0.1};
  double sweep_step_rad_{0.087};
  double footprint_sample_spacing_{0.15};
  double rotation_centre_x_{0.0};
  double window_timeout_sec_{2.0};
  double pointcloud_timeout_sec_{1.0};
  double executor_status_timeout_sec_{2.0};
  std::vector<std::string> road_subtypes_;
  double spot_search_step_m_{0.25};
  double spot_search_max_m_{300.0};
  double spot_min_distance_m_{0.6};
  double spot_entry_margin_m_{0.5};
  double spot_reached_tolerance_m_{0.6};
  double spot_research_period_sec_{1.0};
  double spot_stop_overshoot_m_{0.7};
  double spot_settle_sec_{1.0};
  std::optional<double> stopped_since_;
  // [K-TURN 2026-12-21]
  std::string k_turn_controller_node_{"/control/trajectory_follower/controller_node_exe"};
  std::vector<std::string> k_turn_param_names_;
  std::vector<double> k_turn_param_values_;
  std::string k_turn_snapshot_file_;
  double turnaround_status_timeout_sec_{1.0};
  double k_turn_goal_ahead_m_{0.0};
  enum class ProfileState { NORMAL, SNAPSHOT, SETTING, ACTIVE };
  ProfileState profile_state_{ProfileState::NORMAL};
  std::vector<rclcpp::Parameter> profile_snapshot_;
  bool startup_restore_pending_{false};
  std::shared_ptr<rclcpp::AsyncParametersClient> controller_params_;
  std::optional<geometry_msgs::msg::Pose> turnaround_goal_;
  uint32_t turnaround_goal_id_{0};
  TurnaroundStatus::ConstSharedPtr turnaround_status_;
  rclcpp::Time turnaround_status_at_{0, 0, RCL_ROS_TIME};
  std::string base_frame_{"base_link"};
  std::string velocity_limit_sender_{"turn_in_place"};
  Footprint footprint_;  // relative to the rotation centre

  TurnInPlaceDecision decision_;
  DecisionOutput last_output_;
  DecisionInput last_input_;
  bool holding_{false};
  std::vector<RoadPolygon> road_polygons_;
  // [NO-TURN LANELETS 2026-11-09] lanelets tagged no_turn_lanelet_tag=yes: the body may not sweep
  // into them while turning; the robot backs up until it is out of them.
  std::vector<RoadPolygon> no_turn_polygons_;
  // [REVERSE-DIRECT 2026-12-23] lanelets tagged one of reverse_direct_crossing_tags_ = true/yes
  std::vector<RoadPolygon> crossing_polygons_;
  std::vector<std::string> reverse_direct_crossing_tags_;
  double reverse_direct_crossing_margin_m_{0.3};
  double base_front_m_{0.0};  // base_link to the front / rear of the body
  double base_rear_m_{0.0};
  ReverseDirectCheck reverse_direct_{};
  double reverse_direct_logged_at_{-1.0e9};
  std::string no_turn_lanelet_tag_{"disable_turn_in_place"};
  std::optional<TurnSpot> turn_spot_;
  double last_spot_search_time_{-1.0e9};

  // inputs
  autoware::route_handler::RouteHandler route_handler_;
  bool map_ready_{false};
  LaneletMapBin::ConstSharedPtr map_msg_;
  LaneletRoute::ConstSharedPtr route_;
  bool route_changed_{false};
  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  ActiveRouteWindow::ConstSharedPtr window_;
  OperationModeState::ConstSharedPtr operation_mode_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud_;
  TurnInPlaceStatus::ConstSharedPtr executor_status_;

  rclcpp::Subscription<LaneletMapBin>::SharedPtr sub_map_;
  rclcpp::Subscription<LaneletRoute>::SharedPtr sub_route_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<ActiveRouteWindow>::SharedPtr sub_window_;
  rclcpp::Subscription<OperationModeState>::SharedPtr sub_operation_mode_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pointcloud_;
  rclcpp::Subscription<TurnInPlaceStatus>::SharedPtr sub_executor_status_;
  rclcpp::Subscription<TurnaroundStatus>::SharedPtr sub_turnaround_status_;
  rclcpp::Publisher<TurnaroundRequest>::SharedPtr pub_turnaround_request_;

  rclcpp::Publisher<TurnInPlaceCommand>::SharedPtr pub_command_;
  rclcpp::Publisher<TurnInPlaceSupervisorState>::SharedPtr pub_state_;
  rclcpp::Publisher<VelocityLimit>::SharedPtr pub_velocity_limit_;
  rclcpp::Publisher<VelocityLimitClearCommand>::SharedPtr pub_clear_velocity_limit_;
  rclcpp::Publisher<ReverseToTurnSpotRequest>::SharedPtr pub_reverse_request_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
  diagnostic_updater::Updater diagnostics_{this};
};

}  // namespace autoware::turn_in_place_supervisor

#endif  // TURN_IN_PLACE_SUPERVISOR_NODE_HPP_
