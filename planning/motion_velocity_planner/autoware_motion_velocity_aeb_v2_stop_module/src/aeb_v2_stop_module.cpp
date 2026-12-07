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

#include "aeb_v2_stop_module.hpp"

#include "autoware/motion_velocity_aeb_v2_stop_module/aeb_v2_ros.hpp"

#include <autoware/motion_utils/marker/marker_helper.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils_rclcpp/parameter.hpp>
#include <autoware_utils_system/stop_watch.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <std_msgs/msg/string.hpp>

#include <Eigen/Geometry>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace autoware::motion_velocity_planner
{
namespace
{
constexpr const char * kNs = "aeb_v2_stop";

double stamp_sec(const builtin_interfaces::msg::Time & t)
{
  return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}
}  // namespace

void AebV2StopModule::init(rclcpp::Node & node, const std::string & module_name)
{
  using autoware_utils_rclcpp::get_or_declare_parameter;
  module_name_ = module_name;
  node_ = &node;
  clock_ = node.get_clock();
  logger_ = node.get_logger().get_child("aeb_v2_stop");

  enable_ = get_or_declare_parameter<bool>(node, std::string(kNs) + ".enable");
  params_ = aeb_v2::load_params(node, kNs);
  base_frame_ = get_or_declare_parameter<std::string>(node, std::string(kNs) + ".base_frame");
  imu_timeout_ = get_or_declare_parameter<double>(node, std::string(kNs) + ".imu.timeout");
  control_timeout_ =
    get_or_declare_parameter<double>(node, std::string(kNs) + ".control.timeout");

  // vehicle geometry
  const auto vi = autoware::vehicle_info_utils::VehicleInfoUtils(node).getVehicleInfo();
  params_.front_offset = vi.max_longitudinal_offset_m;
  params_.half_width = 0.5 * vi.vehicle_width_m;
  params_.max_curvature = std::tan(vi.max_steer_angle_rad) / std::max(vi.wheel_base_m, 0.1);
  wheel_base_ = std::max(vi.wheel_base_m, 0.1);
  checker_ = std::make_unique<aeb_v2::AebV2Checker>(params_);

  const auto qos = rclcpp::QoS(1).best_effort();
  sub_cloud_ = std::make_unique<CloudSub>(
    &node, get_or_declare_parameter<std::string>(node, std::string(kNs) + ".pointcloud.topic"),
    qos);
  use_ground_ = get_or_declare_parameter<bool>(node, std::string(kNs) + ".ground.enable");
  ground_max_stamp_diff_ =
    get_or_declare_parameter<double>(node, std::string(kNs) + ".ground.max_stamp_diff");
  ground_ = std::make_unique<autoware::low_obstacle_filter::LowObstacleFilter>(
    aeb_v2::load_ground_params(node, kNs));
  sub_ground_ = std::make_unique<CloudSub>(
    &node, get_or_declare_parameter<std::string>(node, std::string(kNs) + ".ground.topic"), qos);
  sub_mpc_ = std::make_unique<TrajSub>(
    &node, get_or_declare_parameter<std::string>(node, std::string(kNs) + ".mpc_path.topic"),
    qos);
  sub_imu_ = std::make_unique<ImuSub>(
    &node, get_or_declare_parameter<std::string>(node, std::string(kNs) + ".imu.topic"), qos);
  sub_control_ = std::make_unique<ControlSub>(
    &node, get_or_declare_parameter<std::string>(node, std::string(kNs) + ".control.topic"), qos);

  virtual_wall_publisher_ =
    node.create_publisher<visualization_msgs::msg::MarkerArray>("~/aeb_v2_stop/virtual_walls", 1);
  debug_publisher_ =
    node.create_publisher<visualization_msgs::msg::MarkerArray>("~/aeb_v2_stop/debug_markers", 1);
  processing_time_publisher_ = node.create_publisher<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "~/debug/aeb_v2_stop/processing_time_ms", 1);
  state_publisher_ = node.create_publisher<std_msgs::msg::String>("~/debug/aeb_v2_stop/state", 1);
  planning_factor_interface_ =
    std::make_unique<autoware::planning_factor_interface::PlanningFactorInterface>(
      &node, "aeb_v2_stop");

  RCLCPP_INFO(
    logger_,
    "AEB v2 stop %s: front_offset %.2f half_width %.2f (+%.2f) max_curvature %.2f",
    enable_ ? "enabled" : "DISABLED (aeb_v2_stop.enable=false)", params_.front_offset,
    params_.half_width, params_.lateral_margin, params_.max_curvature);
}

void AebV2StopModule::update_parameters(const std::vector<rclcpp::Parameter> & parameters)
{
  for (const auto & p : parameters) {
    if (p.get_name() == std::string(kNs) + ".enable") enable_ = p.as_bool();
  }
  if (!aeb_v2::update_params(parameters, kNs, params_)) {
    RCLCPP_WARN(logger_, "rejected invalid aeb_v2_stop parameter update");
    return;
  }
  if (checker_) checker_->set_params(params_);
}

std::optional<std::vector<aeb_v2::Point3>> AebV2StopModule::to_base_frame(
  const sensor_msgs::msg::PointCloud2 & msg)
{
  auto pts = aeb_v2::cloud_to_points(msg);
  if (msg.header.frame_id.empty() || msg.header.frame_id == base_frame_) return pts;
  if (!tf_buffer_) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(clock_);
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  }
  try {
    const auto tf =
      tf_buffer_->lookupTransform(base_frame_, msg.header.frame_id, tf2::TimePointZero);
    const Eigen::Affine3f t = tf2::transformToEigen(tf.transform).cast<float>();
    for (auto & p : pts) {
      const Eigen::Vector3f q = t * Eigen::Vector3f(p.x, p.y, p.z);
      p = {q.x(), q.y(), q.z()};
    }
    return pts;
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000, "pointcloud %s -> %s: %s", msg.header.frame_id.c_str(),
      base_frame_.c_str(), e.what());
    return std::nullopt;
  }
}

bool AebV2StopModule::update_cloud([[maybe_unused]] const rclcpp::Time & now)
{
  if (const auto g = sub_ground_->take_data()) last_ground_msg_ = g;
  const auto msg = sub_cloud_->take_data();
  if (!msg || msg == last_cloud_msg_) return cloud_stamp_ >= 0.0;
  last_cloud_msg_ = msg;
  auto pts = to_base_frame(*msg);
  if (!pts) return cloud_stamp_ >= 0.0;

  // z -> height above the local ground of the same scan; without it fall back to base_link z
  ground_used_ = false;
  if (
    use_ground_ && last_ground_msg_ &&
    std::abs(stamp_sec(last_ground_msg_->header.stamp) - stamp_sec(msg->header.stamp)) <=
      ground_max_stamp_diff_) {
    if (const auto g = to_base_frame(*last_ground_msg_)) {
      aeb_v2::to_height_above_ground(*pts, *g, *ground_);
      ground_used_ = true;
    }
  }
  if (use_ground_ && !ground_used_) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "no ground cloud of the same scan, using base_link z as height");
  }
  cloud_ = std::move(*pts);
  cloud_stamp_ = stamp_sec(msg->header.stamp);
  return true;
}

VelocityPlanningResult AebV2StopModule::plan(
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & raw_trajectory_points,
  [[maybe_unused]] const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> &
    smoothed_trajectory_points,
  const std::shared_ptr<const PlannerData> planner_data)
{
  autoware_utils_system::StopWatch<std::chrono::milliseconds> sw;
  sw.tic();
  VelocityPlanningResult result;
  const auto now = clock_->now();
  const auto & ego_pose = planner_data->current_odometry.pose.pose;
  const double v = planner_data->current_odometry.twist.twist.linear.x;

  const auto clear_outputs = [&]() {
    if (was_stopping_) {
      virtual_wall_publisher_->publish(
        autoware::motion_utils::createDeletedStopVirtualWallMarker(now, 0));
      was_stopping_ = false;
    }
  };

  // forward driving only: reverse paths use a different yaw convention and the zone would
  // be behind the rear bumper
  if (
    !enable_ || raw_trajectory_points.size() < 2 || !planner_data->is_driving_forward ||
    v < -params_.min_speed) {
    checker_->reset();
    clear_outputs();
    return result;
  }

  aeb_v2::Inputs in;
  in.now = now.seconds();
  in.velocity = v;

  // planning trajectory
  const size_t seg_idx = planner_data->find_segment_index(raw_trajectory_points, ego_pose);
  double lat_dev = 0.0;
  in.planning_path = aeb_v2::trajectory_to_base_link(
    raw_trajectory_points, seg_idx, ego_pose, params_.max_length + 1.0, &lat_dev);
  in.lateral_deviation = lat_dev;

  // MPC predicted trajectory
  if (const auto m = sub_mpc_->take_data()) last_mpc_ = m;
  if (
    last_mpc_ && last_mpc_->points.size() >= 2 &&
    in.now - stamp_sec(last_mpc_->header.stamp) <= params_.path_timeout) {
    const size_t mpc_seg =
      autoware::motion_utils::findNearestSegmentIndex(last_mpc_->points, ego_pose.position);
    in.mpc_path = aeb_v2::trajectory_to_base_link(
      last_mpc_->points, mpc_seg, ego_pose, params_.max_length + 1.0);
  }

  // IMU yaw rate and the yaw rate the control command asks for
  if (const auto m = sub_imu_->take_data()) last_imu_ = m;
  if (last_imu_ && in.now - stamp_sec(last_imu_->header.stamp) <= imu_timeout_) {
    in.measured_yaw_rate = last_imu_->angular_velocity.z;
  }
  if (const auto m = sub_control_->take_data()) last_control_ = m;
  if (last_control_ && in.now - stamp_sec(last_control_->stamp) <= control_timeout_) {
    in.expected_yaw_rate =
      v * std::tan(static_cast<double>(last_control_->lateral.steering_tire_angle)) / wheel_base_;
  }

  if (update_cloud(now)) {
    in.cloud = &cloud_;
    in.cloud_stamp = cloud_stamp_;
  }

  const auto r = checker_->update(in);
  if (!r.cloud_fresh) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "no fresh pointcloud, AEB v2 is not checking");
  }

  if (r.stop && r.stop_distance) {
    const double dist = *r.stop_distance;
    const double offset_to_seg = autoware::motion_utils::calcLongitudinalOffsetToSegment(
      raw_trajectory_points, seg_idx, ego_pose.position);
    auto stop_pose = autoware::motion_utils::calcLongitudinalOffsetPose(
      raw_trajectory_points, seg_idx, dist + offset_to_seg);
    if (!stop_pose) stop_pose = raw_trajectory_points.back().pose;
    result.stop_points.push_back(stop_pose->position);

    virtual_wall_publisher_->publish(autoware::motion_utils::createStopVirtualWallMarker(
      *stop_pose, "AEB v2 stop", now, 0, params_.front_offset, "", true));
    if (!was_stopping_) {
      RCLCPP_WARN(logger_, "AEB v2 stop: %s", aeb_v2::summary(r).c_str());
    }
    was_stopping_ = true;

    autoware_internal_planning_msgs::msg::SafetyFactor sf;
    sf.type = autoware_internal_planning_msgs::msg::SafetyFactor::POINTCLOUD;
    sf.is_safe = false;
    if (r.stop_obstacle) {
      const double yaw = aeb_v2::yaw_of(ego_pose.orientation);
      geometry_msgs::msg::Point p;
      p.x = ego_pose.position.x + std::cos(yaw) * r.stop_obstacle->x -
            std::sin(yaw) * r.stop_obstacle->y;
      p.y = ego_pose.position.y + std::sin(yaw) * r.stop_obstacle->x +
            std::cos(yaw) * r.stop_obstacle->y;
      p.z = ego_pose.position.z;
      sf.points.push_back(p);
    }
    SafetyFactorArray sfa;
    sfa.factors = {sf};
    sfa.is_safe = false;
    planning_factor_interface_->add(
      dist, *stop_pose, PlanningFactor::STOP, sfa, true, 0.0, 0.0, aeb_v2::summary(r));
  } else {
    if (was_stopping_) RCLCPP_INFO(logger_, "AEB v2 released: %s", aeb_v2::summary(r).c_str());
    clear_outputs();
  }

  publish_debug(r, ego_pose, now);
  autoware_internal_debug_msgs::msg::Float64Stamped t;
  t.stamp = now;
  t.data = sw.toc();
  processing_time_publisher_->publish(t);
  return result;
}

void AebV2StopModule::publish_debug(
  const aeb_v2::Result & r, const geometry_msgs::msg::Pose & ego_pose, const rclcpp::Time & now)
{
  debug_publisher_->publish(aeb_v2::make_markers(r, params_, "map", ego_pose, now));
  std_msgs::msg::String s;
  s.data = aeb_v2::summary(r);
  state_publisher_->publish(s);
}

}  // namespace autoware::motion_velocity_planner

PLUGINLIB_EXPORT_CLASS(
  autoware::motion_velocity_planner::AebV2StopModule,
  autoware::motion_velocity_planner::PluginModuleInterface)
