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

#ifndef AEB_V2_STOP_MODULE_HPP_
#define AEB_V2_STOP_MODULE_HPP_

#include "autoware/motion_velocity_aeb_v2_stop_module/aeb_v2_core.hpp"

#include <autoware/low_obstacle_filter/low_obstacle_filter.hpp>

#include <autoware/motion_velocity_planner_common/plugin_module_interface.hpp>
#include <autoware_utils_rclcpp/polling_subscriber.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::motion_velocity_planner
{

class AebV2StopModule : public PluginModuleInterface
{
public:
  void init(rclcpp::Node & node, const std::string & module_name) override;
  void update_parameters(const std::vector<rclcpp::Parameter> & parameters) override;
  VelocityPlanningResult plan(
    const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & raw_trajectory_points,
    const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & smoothed_trajectory_points,
    const std::shared_ptr<const PlannerData> planner_data) override;
  std::string get_module_name() const override { return module_name_; }
  RequiredSubscriptionInfo getRequiredSubscriptions() const override { return {}; }
  void publish_planning_factor() override { planning_factor_interface_->publish(); }

private:
  bool update_cloud(const rclcpp::Time & now);
  std::optional<std::vector<aeb_v2::Point3>> to_base_frame(const sensor_msgs::msg::PointCloud2 & msg);
  void publish_debug(
    const aeb_v2::Result & result, const geometry_msgs::msg::Pose & ego_pose,
    const rclcpp::Time & now);

  std::string module_name_;
  rclcpp::Node * node_{nullptr};
  rclcpp::Clock::SharedPtr clock_;
  bool enable_{false};
  aeb_v2::Params params_;
  std::unique_ptr<aeb_v2::AebV2Checker> checker_;

  std::string base_frame_{"base_link"};
  double imu_timeout_{0.3};
  double control_timeout_{0.3};
  double wheel_base_{0.6};

  using CloudSub = autoware_utils_rclcpp::InterProcessPollingSubscriber<sensor_msgs::msg::PointCloud2>;
  using TrajSub = autoware_utils_rclcpp::InterProcessPollingSubscriber<
    autoware_planning_msgs::msg::Trajectory>;
  using ImuSub = autoware_utils_rclcpp::InterProcessPollingSubscriber<sensor_msgs::msg::Imu>;
  using ControlSub =
    autoware_utils_rclcpp::InterProcessPollingSubscriber<autoware_control_msgs::msg::Control>;
  std::unique_ptr<CloudSub> sub_cloud_;
  std::unique_ptr<CloudSub> sub_ground_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr last_ground_msg_;
  std::unique_ptr<autoware::low_obstacle_filter::LowObstacleFilter> ground_;
  bool use_ground_{true};
  double ground_max_stamp_diff_{0.15};
  bool ground_used_{false};
  std::unique_ptr<TrajSub> sub_mpc_;
  std::unique_ptr<ImuSub> sub_imu_;
  std::unique_ptr<ControlSub> sub_control_;

  sensor_msgs::msg::PointCloud2::ConstSharedPtr last_cloud_msg_;
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr last_mpc_;
  sensor_msgs::msg::Imu::ConstSharedPtr last_imu_;
  autoware_control_msgs::msg::Control::ConstSharedPtr last_control_;
  std::vector<aeb_v2::Point3> cloud_;
  double cloud_stamp_{-1.0};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;
  bool was_stopping_{false};
};

}  // namespace autoware::motion_velocity_planner

#endif  // AEB_V2_STOP_MODULE_HPP_
