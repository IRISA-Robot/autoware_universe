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

// Standalone AEB v2 check for bag replay / offline evaluation. Runs exactly the same
// AebV2Checker as the motion_velocity_planner plugin, once per pointcloud, with `now` = the
// pointcloud stamp. It does not change any trajectory; it publishes
//   ~/output/state          std_msgs/String   (summary, same as the plugin)
//   ~/output/stop           std_msgs/Bool
//   ~/output/markers        MarkerArray       (swept polygons in base_link)
// and, if the parameter log_path is set, one JSON line per pointcloud (stamp, state, polygons)
// so offline evaluation does not depend on the recorder keeping every message.

#include "autoware/motion_velocity_aeb_v2_stop_module/aeb_v2_ros.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <memory>
#include <string>

namespace autoware::motion_velocity_planner::aeb_v2
{
namespace
{
double sec(const builtin_interfaces::msg::Time & t)
{
  return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}
}  // namespace

class AebV2CheckNode : public rclcpp::Node
{
public:
  explicit AebV2CheckNode(const rclcpp::NodeOptions & options)
  : Node("aeb_v2_check", options)
  {
    params_ = load_params(*this, "aeb_v2_stop");
    params_.front_offset = declare_parameter<double>("vehicle.front_offset", 0.9);
    params_.half_width = declare_parameter<double>("vehicle.half_width", 0.35);
    wheel_base_ = declare_parameter<double>("vehicle.wheel_base", 0.6);
    params_.max_curvature =
      std::tan(declare_parameter<double>("vehicle.max_steer_angle", 0.785)) / wheel_base_;
    checker_ = std::make_unique<AebV2Checker>(params_);
    const auto log_path = declare_parameter<std::string>("log_path", "");
    if (!log_path.empty()) log_.open(log_path);

    const auto qos = rclcpp::QoS(50).best_effort();
    sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "~/input/pointcloud", qos, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
        on_cloud(*m);
      });
    ground_ = std::make_unique<autoware::low_obstacle_filter::LowObstacleFilter>(
      load_ground_params(*this, "aeb_v2_stop"));
    use_ground_ = declare_parameter<bool>("aeb_v2_stop.ground.enable", true);
    ground_max_stamp_diff_ = declare_parameter<double>("aeb_v2_stop.ground.max_stamp_diff", 0.15);
    sub_ground_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "~/input/ground_pointcloud", qos, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
        grounds_.push_back(m);
        while (grounds_.size() > 10) grounds_.pop_front();
      });
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "~/input/odometry", qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { odom_ = m; });
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "~/input/imu", qos, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { imu_ = m; });
    sub_control_ = create_subscription<autoware_control_msgs::msg::Control>(
      "~/input/control_cmd", qos,
      [this](autoware_control_msgs::msg::Control::ConstSharedPtr m) { control_ = m; });
    sub_traj_ = create_subscription<autoware_planning_msgs::msg::Trajectory>(
      "~/input/trajectory", qos,
      [this](autoware_planning_msgs::msg::Trajectory::ConstSharedPtr m) { traj_ = m; });
    sub_mpc_ = create_subscription<autoware_planning_msgs::msg::Trajectory>(
      "~/input/mpc_predicted_trajectory", qos,
      [this](autoware_planning_msgs::msg::Trajectory::ConstSharedPtr m) { mpc_ = m; });
    pub_state_ = create_publisher<std_msgs::msg::String>("~/output/state", 10);
    pub_stop_ = create_publisher<std_msgs::msg::Bool>("~/output/stop", 10);
    pub_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/output/markers", 10);
  }

private:
  void on_cloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    if (!odom_) return;
    const auto t_start = std::chrono::steady_clock::now();
    const double now = sec(msg.header.stamp);
    const auto & ego = odom_->pose.pose;
    const double v = odom_->twist.twist.linear.x;
    if (v < -params_.min_speed) {
      checker_->reset();
      return;
    }
    Inputs in;
    in.now = now;
    in.velocity = v;
    if (traj_ && traj_->points.size() >= 2) {
      const size_t seg = autoware::motion_utils::findNearestSegmentIndex(traj_->points, ego.position);
      double lat = 0.0;
      in.planning_path =
        trajectory_to_base_link(traj_->points, seg, ego, params_.max_length + 1.0, &lat);
      in.lateral_deviation = lat;
    }
    if (mpc_ && mpc_->points.size() >= 2 && now - sec(mpc_->header.stamp) <= params_.path_timeout) {
      const size_t mseg = autoware::motion_utils::findNearestSegmentIndex(mpc_->points, ego.position);
      in.mpc_path = trajectory_to_base_link(mpc_->points, mseg, ego, params_.max_length + 1.0);
    }
    if (imu_ && std::abs(now - sec(imu_->header.stamp)) <= 0.3) {
      in.measured_yaw_rate = imu_->angular_velocity.z;
    }
    if (control_ && std::abs(now - sec(control_->stamp)) <= 0.3) {
      in.expected_yaw_rate =
        v * std::tan(static_cast<double>(control_->lateral.steering_tire_angle)) / wheel_base_;
    }
    cloud_ = cloud_to_points(msg);  // the inputs must already be in base_link
    bool ground_used = false;
    if (use_ground_) {
      sensor_msgs::msg::PointCloud2::ConstSharedPtr best;
      for (const auto & g : grounds_) {
        if (!best || std::abs(sec(g->header.stamp) - now) < std::abs(sec(best->header.stamp) - now)) best = g;
      }
      if (best && std::abs(sec(best->header.stamp) - now) <= ground_max_stamp_diff_) {
        to_height_above_ground(cloud_, cloud_to_points(*best), *ground_);
        ground_used = true;
      }
    }
    in.cloud = &cloud_;
    in.cloud_stamp = now;

    const auto r = checker_->update(in);
    const double proc_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
    std_msgs::msg::String s;
    s.data = summary(r);
    pub_state_->publish(s);
    std_msgs::msg::Bool b;
    b.data = r.stop;
    pub_stop_->publish(b);
    geometry_msgs::msg::Pose identity;
    identity.orientation.w = 1.0;
    pub_markers_->publish(make_markers(r, params_, "base_link", identity, msg.header.stamp));
    if (log_.is_open()) write_log(now, v, r, proc_ms, ground_used, cloud_.size());
  }

  void write_log(double stamp, double v, const Result & r, double proc_ms, bool ground_used, size_t n)
  {
    char buf[160];
    std::snprintf(
      buf, sizeof(buf),
      "{\"stamp\": %.6f, \"v\": %.3f, \"stop\": %d, \"proc_ms\": %.3f, \"ground\": %d, \"points\": %zu, \"valid\": %d",
      stamp, v, r.stop ? 1 : 0, proc_ms, ground_used ? 1 : 0, n, r.valid_points);
    log_ << buf << ", \"state\": \"" << summary(r) << "\", \"checks\": {";
    bool first = true;
    for (const auto & c : r.checks) {
      if (!c.used) continue;
      log_ << (first ? "" : ", ") << "\"" << c.name << "\": {\"hits\": " << c.hits << ", \"polygon\": [";
      first = false;
      for (size_t i = 0; i < c.polygon.size(); ++i) {
        std::snprintf(buf, sizeof(buf), "%s[%.3f, %.3f]", i ? ", " : "", c.polygon[i].x, c.polygon[i].y);
        log_ << buf;
      }
      log_ << "]}";
    }
    log_ << "}";
    if (r.stop_obstacle) {
      std::snprintf(buf, sizeof(buf), ", \"stop_obstacle\": [%.3f, %.3f]", r.stop_obstacle->x, r.stop_obstacle->y);
      log_ << buf;
    }
    log_ << "}\n";
    log_.flush();
  }

  Params params_;
  std::ofstream log_;
  std::unique_ptr<autoware::low_obstacle_filter::LowObstacleFilter> ground_;
  bool use_ground_{true};
  double ground_max_stamp_diff_{0.15};
  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> grounds_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_ground_;
  double wheel_base_{0.6};
  std::unique_ptr<AebV2Checker> checker_;
  std::vector<Point3> cloud_;
  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  sensor_msgs::msg::Imu::ConstSharedPtr imu_;
  autoware_control_msgs::msg::Control::ConstSharedPtr control_;
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr traj_;
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr mpc_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<autoware_control_msgs::msg::Control>::SharedPtr sub_control_;
  rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr sub_traj_;
  rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr sub_mpc_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_stop_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
};

}  // namespace autoware::motion_velocity_planner::aeb_v2

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<autoware::motion_velocity_planner::aeb_v2::AebV2CheckNode>(
    rclcpp::NodeOptions{}));
  rclcpp::shutdown();
  return 0;
}
