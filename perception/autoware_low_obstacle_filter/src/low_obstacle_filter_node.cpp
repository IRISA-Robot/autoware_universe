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

#include "low_obstacle_filter_node.hpp"

#include <Eigen/Geometry>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

namespace autoware::low_obstacle_filter
{

LowObstacleFilterNode::LowObstacleFilterNode(const rclcpp::NodeOptions & options)
: Node("low_obstacle_filter", options),
  filter_(Params{}),
  tf_buffer_(get_clock()),
  tf_listener_(tf_buffer_)
{
  target_frame_ = declare_parameter<std::string>("target_frame");
  params_.crop_x_min = declare_parameter<double>("crop_box.x_min");
  params_.crop_x_max = declare_parameter<double>("crop_box.x_max");
  params_.crop_y_min = declare_parameter<double>("crop_box.y_min");
  params_.crop_y_max = declare_parameter<double>("crop_box.y_max");
  params_.crop_z_min = declare_parameter<double>("crop_box.z_min");
  params_.crop_z_max = declare_parameter<double>("crop_box.z_max");
  params_.ground_cell_size = declare_parameter<double>("ground.cell_size");
  params_.ground_percentile = declare_parameter<double>("ground.percentile");
  params_.ground_min_points_per_cell = declare_parameter<int>("ground.min_points_per_cell");
  params_.ground_search_cells = declare_parameter<int>("ground.search_cells");
  params_.ground_fallback_z = declare_parameter<double>("ground.fallback_z");
  params_.ground_max_step = declare_parameter<double>("ground.max_step");
  params_.ground_slope_correction = declare_parameter<double>("ground.slope_correction");
  params_.candidate_min_height = declare_parameter<double>("height.candidate_min");
  params_.min_height = declare_parameter<double>("height.min");
  params_.tall_height = declare_parameter<double>("height.tall");
  params_.max_height = declare_parameter<double>("height.max");
  params_.max_cluster_top_height = declare_parameter<double>("height.max_cluster_top");
  params_.column_radius = declare_parameter<double>("column_radius");
  params_.cluster_tolerance = declare_parameter<double>("cluster.tolerance");
  params_.min_cluster_points = declare_parameter<int>("cluster.min_points");
  const double max_sync_interval = declare_parameter<double>("max_sync_interval");
  watchdog_timeout_ = declare_parameter<double>("watchdog_timeout");
  filter_.set_params(params_);
  last_output_time_ = now();

  const auto qos = rclcpp::SensorDataQoS().keep_last(1).get_rmw_qos_profile();
  sub_obstacle_.subscribe(this, "~/input/obstacle_pointcloud", qos);
  sub_ground_source_.subscribe(this, "~/input/ground_source_pointcloud", qos);
  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(10), sub_obstacle_, sub_ground_source_);
  sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(max_sync_interval));
  sync_->registerCallback(
    std::bind(&LowObstacleFilterNode::on_clouds, this, std::placeholders::_1, std::placeholders::_2));

  pub_ = create_publisher<PointCloud2>("~/output/pointcloud", rclcpp::SensorDataQoS().keep_last(1));

  set_param_res_ = add_on_set_parameters_callback(
    std::bind(&LowObstacleFilterNode::on_set_param, this, std::placeholders::_1));

  stop_watch_ = std::make_unique<autoware_utils::StopWatch<std::chrono::milliseconds>>();
  debug_publisher_ = std::make_unique<autoware_utils::DebugPublisher>(this, get_name());
  stop_watch_->tic("processing_time");

  watchdog_timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(0.5),
    std::bind(&LowObstacleFilterNode::on_watchdog, this));
}

void LowObstacleFilterNode::on_watchdog()
{
  const double silent = (now() - last_output_time_).seconds();
  if (silent > watchdog_timeout_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "no output for %.1f s: are both input pointclouds published and time-synchronised? "
      "obstacle_stop is NOT seeing low obstacles while this lasts",
      silent);
  }
}

std::optional<std::vector<Point3>> LowObstacleFilterNode::to_points(const PointCloud2 & msg)
{
  std::vector<Point3> pts;
  if (msg.width * msg.height == 0) return pts;
  const bool has_xyz = std::any_of(msg.fields.begin(), msg.fields.end(), [](const auto & f) {
    return f.name == "x";
  });
  if (!has_xyz) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "pointcloud has no x/y/z fields");
    return std::nullopt;
  }
  pts.reserve(msg.width * msg.height);
  sensor_msgs::PointCloud2ConstIterator<float> it_x(msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(msg, "z");
  for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) pts.push_back({*it_x, *it_y, *it_z});

  if (msg.header.frame_id != target_frame_) {
    Eigen::Affine3f tf;
    try {
      const auto t = tf_buffer_.lookupTransform(
        target_frame_, msg.header.frame_id, msg.header.stamp,
        rclcpp::Duration::from_seconds(0.05));
      tf = tf2::transformToEigen(t.transform).cast<float>();
    } catch (const tf2::TransformException & e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "cannot transform %s -> %s: %s",
        msg.header.frame_id.c_str(), target_frame_.c_str(), e.what());
      return std::nullopt;
    }
    for (auto & p : pts) {
      const Eigen::Vector3f v = tf * Eigen::Vector3f(p.x, p.y, p.z);
      p = {v.x(), v.y(), v.z()};
    }
  }
  return pts;
}

void LowObstacleFilterNode::on_clouds(
  const PointCloud2::ConstSharedPtr & obstacle_msg,
  const PointCloud2::ConstSharedPtr & ground_source_msg)
{
  stop_watch_->toc("processing_time", true);

  // Always publish (an empty cloud when something is wrong): the motion velocity planner keeps
  // the last cloud it received, so going silent would freeze a stale obstacle in place.
  PointCloud2 out;
  out.header.stamp = obstacle_msg->header.stamp;
  out.header.frame_id = target_frame_;

  std::vector<Point3> result;
  Stats st;
  const auto obstacles = to_points(*obstacle_msg);
  const auto ground_source = to_points(*ground_source_msg);
  if (obstacles && ground_source) {
    std::lock_guard<std::mutex> lock(mutex_);
    result = filter_.filter(*ground_source, *obstacles, &st);
  }

  out.height = 1;
  out.width = static_cast<uint32_t>(result.size());
  sensor_msgs::PointCloud2Modifier modifier(out);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(result.size());
  sensor_msgs::PointCloud2Iterator<float> ox(out, "x");
  sensor_msgs::PointCloud2Iterator<float> oy(out, "y");
  sensor_msgs::PointCloud2Iterator<float> oz(out, "z");
  for (const auto & p : result) {
    *ox = p.x;
    *oy = p.y;
    *oz = p.z;
    ++ox;
    ++oy;
    ++oz;
  }
  out.is_dense = true;
  pub_->publish(out);
  last_output_time_ = now();

  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/processing_time_ms", stop_watch_->toc("processing_time", true));
  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/kept_clusters", static_cast<double>(st.kept_clusters));
  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/output_points", static_cast<double>(st.output_points));
}

rcl_interfaces::msg::SetParametersResult LowObstacleFilterNode::on_set_param(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock(mutex_);
  Params p = params_;
  for (const auto & prm : parameters) {
    const auto & n = prm.get_name();
    if (n == "height.min") p.min_height = prm.as_double();
    else if (n == "height.tall") p.tall_height = prm.as_double();
    else if (n == "height.max_cluster_top") p.max_cluster_top_height = prm.as_double();
    else if (n == "height.candidate_min") p.candidate_min_height = prm.as_double();
    else if (n == "column_radius") p.column_radius = prm.as_double();
    else if (n == "cluster.tolerance") p.cluster_tolerance = prm.as_double();
    else if (n == "cluster.min_points") p.min_cluster_points = static_cast<int>(prm.as_int());
    else if (n == "ground.percentile") p.ground_percentile = prm.as_double();
    else if (n == "ground.max_step") p.ground_max_step = prm.as_double();
    else if (n == "ground.slope_correction") p.ground_slope_correction = prm.as_double();
  }
  params_ = p;
  filter_.set_params(params_);
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  return res;
}

}  // namespace autoware::low_obstacle_filter

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::low_obstacle_filter::LowObstacleFilterNode)
