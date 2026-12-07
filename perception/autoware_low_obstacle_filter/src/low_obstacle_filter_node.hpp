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

#ifndef LOW_OBSTACLE_FILTER_NODE_HPP_
#define LOW_OBSTACLE_FILTER_NODE_HPP_

#include "autoware/low_obstacle_filter/low_obstacle_filter.hpp"

#include <autoware_utils/ros/debug_publisher.hpp>
#include <autoware_utils/system/stop_watch.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace autoware::low_obstacle_filter
{

class LowObstacleFilterNode : public rclcpp::Node
{
public:
  explicit LowObstacleFilterNode(const rclcpp::NodeOptions & options);

private:
  using PointCloud2 = sensor_msgs::msg::PointCloud2;
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<PointCloud2, PointCloud2>;

  void on_clouds(
    const PointCloud2::ConstSharedPtr & obstacle_msg,
    const PointCloud2::ConstSharedPtr & ground_source_msg);
  std::optional<std::vector<Point3>> to_points(const PointCloud2 & msg);
  rcl_interfaces::msg::SetParametersResult on_set_param(
    const std::vector<rclcpp::Parameter> & parameters);

  void on_watchdog();

  std::string target_frame_;
  std::mutex mutex_;  // guards params_ / filter_ against the parameter callback
  Params params_;
  LowObstacleFilter filter_;

  message_filters::Subscriber<PointCloud2> sub_obstacle_;
  message_filters::Subscriber<PointCloud2> sub_ground_source_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  OnSetParametersCallbackHandle::SharedPtr set_param_res_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Time last_output_time_;
  double watchdog_timeout_{1.0};
  std::unique_ptr<autoware_utils::StopWatch<std::chrono::milliseconds>> stop_watch_;
  std::unique_ptr<autoware_utils::DebugPublisher> debug_publisher_;
};

}  // namespace autoware::low_obstacle_filter

#endif  // LOW_OBSTACLE_FILTER_NODE_HPP_
