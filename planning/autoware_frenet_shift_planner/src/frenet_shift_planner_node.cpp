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

// [NEW-AVOIDANCE 2026-12-11] Lane-driving avoidance by frenet shifts of the behavior path.
//
// The algorithm is the stuck-recovery "always" frenet follower
// (StuckRecoverySupervisorNode::update_reference_following, branch feat/recovery-always), moved
// to where path_optimizer / path_sampler sit: path in, trajectory out, so that
// motion_velocity_planner (obstacle_stop, AEB v2, cruise) still judges what is driven.  In
// recovery-always mode that trajectory bypassed those modules and a person was hit (2026-12-11).
//
// Every cycle the reference path is shifted sideways by quintic d(s) candidates -- from where
// the robot is (offset d0, slope d0') to a target offset over a transition length, then held --
// and every candidate's whole footprint is checked against the obstacle points and the objects'
// whole shapes.  The cheapest candidate that is free over the horizon is driven; a side once
// committed to costs extra to leave, a shift in hand is kept unless a new one is clearly cheaper.
// Replanned from the robot every cycle: the path comes back as soon as an obstacle is gone and
// changes as soon as one moves.  When nothing gets through, the candidate that gets furthest is
// driven with a stop short of what blocks it; the stuck supervisor (mode recovery) takes it from
// there with A*.
//
// Differences from the recovery version: obstacles come straight from the planning pointcloud
// (the cloud obstacle_stop uses) instead of the recovery costmap, the walls are the behavior
// path's drivable bounds, the velocity is the behavior path's (stop lines, slow zones) capped only
// in front of a blockage, and the rest of the path beyond the horizon is appended so that the
// trajectory does not end -- and the velocity smoother does not plan a stop -- at the horizon.

#include "autoware/frenet_shift_planner/frenet_shift_planner_node.hpp"

#include <autoware_utils/math/normalization.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/utils.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <boost/geometry/algorithms/covered_by.hpp>
#include <boost/geometry/algorithms/disjoint.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/Polygon.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::frenet_shift_planner
{
namespace
{
double dist2d(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
{
  return std::hypot(a.position.x - b.position.x, a.position.y - b.position.y);
}

// The pose turned around (yaw + pi): converts a backward path between its two yaw conventions.
geometry_msgs::msg::Pose turned(const geometry_msgs::msg::Pose & r)
{
  geometry_msgs::msg::Pose p = r;
  const double yaw = tf2::getYaw(r.orientation) + M_PI;
  p.orientation.x = 0.0;
  p.orientation.y = 0.0;
  p.orientation.z = std::sin(yaw * 0.5);
  p.orientation.w = std::cos(yaw * 0.5);
  return p;
}

geometry_msgs::msg::Pose shifted(const geometry_msgs::msg::Pose & r, const double d, const double dd)
{
  const double ry = tf2::getYaw(r.orientation);
  geometry_msgs::msg::Pose p = r;
  p.position.x = r.position.x - std::sin(ry) * d;
  p.position.y = r.position.y + std::cos(ry) * d;
  const double yaw = ry + std::atan(dd);
  p.orientation.x = 0.0;
  p.orientation.y = 0.0;
  p.orientation.z = std::sin(yaw * 0.5);
  p.orientation.w = std::cos(yaw * 0.5);
  return p;
}

bool point_in_polygon(
  const std::vector<std::pair<double, double>> & poly, const double x, const double y)
{
  bool in = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const auto & a = poly[i];
    const auto & b = poly[j];
    if (
      (a.second > y) != (b.second > y) &&
      x < (b.first - a.first) * (y - a.second) / (b.second - a.second) + a.first) {
      in = !in;
    }
  }
  return in;
}
}  // namespace

FrenetShiftPlannerNode::FrenetShiftPlannerNode(const rclcpp::NodeOptions & options)
: Node("frenet_shift_planner", options), route_handler_()
{
  p_.lookahead_m = declare_parameter<double>("lookahead_m", p_.lookahead_m);
  p_.max_offset_m = declare_parameter<double>("max_offset_m", p_.max_offset_m);
  p_.offset_step_m = declare_parameter<double>("offset_step_m", p_.offset_step_m);
  p_.lengths_m = declare_parameter<std::vector<double>>("lengths_m", p_.lengths_m);
  p_.max_curvature = declare_parameter<double>("max_curvature", p_.max_curvature);
  p_.max_lateral_accel = declare_parameter<double>("max_lateral_accel", p_.max_lateral_accel);
  p_.max_heading_rad = declare_parameter<double>("max_heading_rad", p_.max_heading_rad);
  p_.margin_m = declare_parameter<double>("margin_m", p_.margin_m);
  p_.narrow_margin_m = declare_parameter<double>("narrow_margin_m", p_.narrow_margin_m);
  p_.hold_margin_m = declare_parameter<double>("hold_margin_m", p_.hold_margin_m);
  p_.wall_margin_m = declare_parameter<double>("wall_margin_m", p_.wall_margin_m);
  p_.stop_gap_m = declare_parameter<double>("stop_gap_m", p_.stop_gap_m);
  p_.stop_decel = declare_parameter<double>("stop_decel", p_.stop_decel);
  p_.w_offset = declare_parameter<double>("w_offset", p_.w_offset);
  p_.w_change = declare_parameter<double>("w_change", p_.w_change);
  p_.w_length = declare_parameter<double>("w_length", p_.w_length);
  p_.commit_dist_m = declare_parameter<double>("commit_dist_m", p_.commit_dist_m);
  p_.w_side_flip = declare_parameter<double>("w_side_flip", p_.w_side_flip);
  p_.switch_margin = declare_parameter<double>("switch_margin", p_.switch_margin);
  p_.disable_tag_ramp_m = declare_parameter<double>("disable_tag_ramp_m", p_.disable_tag_ramp_m);
  p_.crossing_max_lookahead_m =
    declare_parameter<double>("crossing_max_lookahead_m", p_.crossing_max_lookahead_m);
  p_.back_length_m = declare_parameter<double>("back_length_m", p_.back_length_m);
  p_.side_release_push_m = declare_parameter<double>("side_release_push_m", p_.side_release_push_m);
  p_.side_release_time_s = declare_parameter<double>("side_release_time_s", p_.side_release_time_s);
  p_.replan_deviation_m = declare_parameter<double>("replan_deviation_m", p_.replan_deviation_m);
  p_.tracking_lag_m = declare_parameter<double>("tracking_lag_m", p_.tracking_lag_m);
  p_.grid_resolution = declare_parameter<double>("grid_resolution", p_.grid_resolution);
  p_.use_pointcloud = declare_parameter<bool>("use_pointcloud", p_.use_pointcloud);
  p_.points_min_z = declare_parameter<double>("points_min_z", p_.points_min_z);
  p_.points_max_z = declare_parameter<double>("points_max_z", p_.points_max_z);
  p_.pointcloud_timeout_sec =
    declare_parameter<double>("pointcloud_timeout_sec", p_.pointcloud_timeout_sec);
  p_.objects_timeout_sec = declare_parameter<double>("objects_timeout_sec", p_.objects_timeout_sec);
  p_.enable_reverse = declare_parameter<bool>("enable_reverse", p_.enable_reverse);

  const auto vehicle_info = autoware::vehicle_info_utils::VehicleInfoUtils(*this).getVehicleInfo();
  vehicle_width_m_ = vehicle_info.vehicle_width_m;
  base_to_front_m_ = vehicle_info.max_longitudinal_offset_m;
  base_to_rear_m_ = vehicle_info.rear_overhang_m;

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
    "~/input/odometry", rclcpp::QoS{1},
    [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) { odom_ = msg; });
  sub_objects_ = create_subscription<autoware_perception_msgs::msg::PredictedObjects>(
    "~/input/objects", rclcpp::QoS{1},
    [this](const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr msg) {
      objects_ = msg;
      objects_at_ = now();
    });
  // [OBJECTS-ONLY 2026-12-15] use_pointcloud false: not subscribed at all -- ground noise in the
  // obstacle_segmentation cloud flickered the shift everywhere (robot log 2026-12-14: every one
  // of 1983 blocks was a cloud point); objects (low obstacles included) are the only input.
  if (p_.use_pointcloud) {
    sub_pointcloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "~/input/pointcloud", rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&FrenetShiftPlannerNode::on_pointcloud, this, std::placeholders::_1));
  }
  RCLCPP_INFO(
    get_logger(), "[frenet] obstacles from %s",
    p_.use_pointcloud ? "objects + obstacle pointcloud" : "objects only (pointcloud not read)");
  sub_map_ = create_subscription<autoware_map_msgs::msg::LaneletMapBin>(
    "~/input/vector_map", rclcpp::QoS{1}.transient_local(),
    [this](const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg) {
      route_handler_.setMap(*msg);
      map_ready_ = true;
      if (route_) {
        route_handler_.setRoute(*route_);
      }
    });
  sub_route_ = create_subscription<autoware_planning_msgs::msg::LaneletRoute>(
    "~/input/route", rclcpp::QoS{1}.transient_local(),
    [this](const autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr msg) {
      route_ = msg;
      if (map_ready_) {
        route_handler_.setRoute(*msg);
      }
      reset_state();
    });
  sub_path_ = create_subscription<Path>(
    "~/input/path", rclcpp::QoS{1},
    std::bind(&FrenetShiftPlannerNode::on_path, this, std::placeholders::_1));

  pub_traj_ = create_publisher<Trajectory>("~/output/path", rclcpp::QoS{1});
  pub_debug_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/debug/markers", 1);
}

void FrenetShiftPlannerNode::reset_state()
{
  target_d_ = 0.0;
  side_ = 0;
  pushed_since_.reset();
  prev_plan_.clear();
}

void FrenetShiftPlannerNode::on_pointcloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!odom_) {
    return;
  }
  geometry_msgs::msg::TransformStamped tf_msg;
  try {
    tf_msg = tf_buffer_->lookupTransform(
      "map", msg->header.frame_id, msg->header.stamp, rclcpp::Duration::from_seconds(0.0));
  } catch (const tf2::TransformException &) {
    try {
      tf_msg = tf_buffer_->lookupTransform("map", msg->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "[frenet] no tf: %s", e.what());
      return;
    }
  }
  tf2::Transform tf;
  tf2::fromMsg(tf_msg.transform, tf);

  auto g = std::make_shared<PointsGrid>();
  const double voxel = std::max(0.02, p_.grid_resolution);
  const double reach = p_.lookahead_m + 5.0;
  g->x0 = odom_->pose.pose.position.x - reach;
  g->y0 = odom_->pose.pose.position.y - reach;
  g->width = g->height = static_cast<int>(std::ceil(2.0 * reach / g->bucket));
  g->buckets.assign(static_cast<size_t>(g->width) * g->height, {});
  g->stamp = msg->header.stamp;
  const int vn = static_cast<int>(std::ceil(2.0 * reach / voxel));
  std::vector<uint8_t> seen(static_cast<size_t>(vn) * vn, 0);

  // Height window only where z is height above the ground: the cloud in base_link.
  const bool filter_z = msg->header.frame_id == "base_link";
  sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");
  for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
    if (!std::isfinite(*it_x) || !std::isfinite(*it_y) || !std::isfinite(*it_z)) {
      continue;
    }
    if (filter_z && (*it_z < p_.points_min_z || *it_z > p_.points_max_z)) {
      continue;
    }
    const tf2::Vector3 q = tf * tf2::Vector3(*it_x, *it_y, *it_z);
    if (q.x() < g->x0 || q.y() < g->y0) {
      continue;
    }
    const int vc = static_cast<int>((q.x() - g->x0) / voxel);
    const int vr = static_cast<int>((q.y() - g->y0) / voxel);
    if (vc >= vn || vr >= vn) {
      continue;
    }
    auto & v = seen[static_cast<size_t>(vr) * vn + vc];
    if (v) {
      continue;  // a point within a voxel of one kept already
    }
    v = 1;
    const int c = std::min(g->width - 1, static_cast<int>((q.x() - g->x0) / g->bucket));
    const int r = std::min(g->height - 1, static_cast<int>((q.y() - g->y0) / g->bucket));
    g->buckets[static_cast<size_t>(r) * g->width + c].emplace_back(
      static_cast<float>(q.x()), static_cast<float>(q.y()));
  }
  grid_ = g;
}

FrenetShiftPlannerNode::Trajectory FrenetShiftPlannerNode::pass_through(
  const Path & path, const double offset) const
{
  Trajectory traj;
  traj.header = path.header;
  for (const auto & pp : path.points) {
    TrajectoryPoint tp;
    tp.pose = std::abs(offset) > 1e-6 ? shifted(pp.pose, offset, 0.0) : pp.pose;
    if (std::abs(offset) > 1e-6) {
      tp.pose.orientation = pp.pose.orientation;
    }
    tp.longitudinal_velocity_mps = pp.longitudinal_velocity_mps;
    tp.lateral_velocity_mps = pp.lateral_velocity_mps;
    tp.heading_rate_rps = pp.heading_rate_rps;
    traj.points.push_back(tp);
  }
  return traj;
}

void FrenetShiftPlannerNode::on_path(const Path::ConstSharedPtr msg)
{
  const auto t_start = std::chrono::steady_clock::now();
  if (!odom_ || msg->points.size() < 2) {
    return;
  }
  const auto now = this->now();

  // [REVERSE-FRENET 2026-12-17] Travel direction of the path: the sign of its first non-zero
  // velocity (reverse_lane_follow emits one direction per path, cut at the gear change).  A path
  // that stands still keeps the last direction.
  int dir = last_dir_;
  for (const auto & pp : msg->points) {
    if (std::abs(pp.longitudinal_velocity_mps) > 1e-3) {
      dir = pp.longitudinal_velocity_mps < 0.0 ? -1 : 1;
      break;
    }
  }
  if (dir != last_dir_) {
    // A shift (and its side) of one leg means nothing on the next one.
    reset_state();
    RCLCPP_INFO(
      get_logger(), "[frenet] path direction: %s", dir < 0 ? "BACKWARD (shifts on)" : "forward");
    last_dir_ = dir;
  }
  if (dir < 0 && !p_.enable_reverse) {
    reset_state();
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "[frenet] backward path: passed through unshifted (enable_reverse false)");
    pub_traj_->publish(pass_through(*msg, 0.0));
    return;
  }
  // Everything below works in the TRAVEL frame: path yaw = direction of travel, "front" of the
  // footprint = the end that leads.  reverse_lane_follow already gives yaw = travel direction;
  // a backward path in Autoware's own convention (yaw = body heading, freespace) is turned around
  // here and turned back on output, so downstream sees the convention it sent.
  bool flip_yaw = false;
  if (dir < 0) {
    int agree = 0;
    int oppose = 0;
    for (size_t i = 0; i + 1 < msg->points.size() && agree + oppose < 20; ++i) {
      const auto & a = msg->points[i].pose;
      const auto & b = msg->points[i + 1].pose;
      const double dx = b.position.x - a.position.x;
      const double dy = b.position.y - a.position.y;
      if (std::hypot(dx, dy) < 0.05) {
        continue;
      }
      const double diff = autoware_utils::normalize_radian(std::atan2(dy, dx) - tf2::getYaw(a.orientation));
      (std::abs(diff) < M_PI_2 ? agree : oppose)++;
    }
    flip_yaw = oppose > agree;
  }
  Path travel_path;
  if (flip_yaw) {
    travel_path = *msg;
    for (auto & pp : travel_path.points) {
      pp.pose = turned(pp.pose);
    }
  }
  const auto & path = flip_yaw ? travel_path.points : msg->points;
  // Footprint along the direction of travel: backing up, the rear overhang leads.
  const double lead_m = dir < 0 ? base_to_rear_m_ : base_to_front_m_;
  const double trail_m = dir < 0 ? base_to_front_m_ : base_to_rear_m_;
  // The robot's heading in the travel frame (backing up it faces against the travel direction).
  const double ego_travel_yaw =
    tf2::getYaw(odom_->pose.pose.orientation) + (dir < 0 ? M_PI : 0.0);

  // Nearest path point to the robot.
  size_t nearest = 0;
  {
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < path.size(); ++i) {
      const double d = dist2d(path[i].pose, odom_->pose.pose);
      if (d < best) {
        best = d;
        nearest = i;
      }
    }
  }
  const auto & base = path[nearest].pose;
  const double base_yaw = tf2::getYaw(base.orientation);
  const double ex = odom_->pose.pose.position.x - base.position.x;
  const double ey = odom_->pose.pose.position.y - base.position.y;
  const double d0 = -std::sin(base_yaw) * ex + std::cos(base_yaw) * ey;  // left positive
  const double heading = autoware_utils::normalize_radian(ego_travel_yaw - base_yaw);
  // Only a robot really off the path gets it unshifted: a sharp heading (after a stop and a tight
  // shift) is planned from with the heading clamped -- passing the path through unshifted there
  // made the trajectory jump sideways and the controller swing out of the lane (sim 2026-12-11).
  if (std::abs(d0) > p_.max_offset_m + 0.3) {
    reset_state();
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "[frenet] robot too far off the path for a shift (%.2f m, %.2f rad): path unshifted", d0,
      heading);
    pub_traj_->publish(pass_through(*msg, 0.0));
    return;
  }
  const double dd0 = std::tan(std::clamp(heading, -p_.max_heading_rad, p_.max_heading_rad));

  // Where the shifts start: on the previous plan at the robot (offset and slope), as long as the
  // robot is on it -- planned from the robot's own pose every cycle, a steering overshoot became
  // the next plan and grew (sim 2026-12-11: 2.2 m out of the lane).  The candidates are still
  // rebuilt every cycle; only their start is the plan's, so the controller keeps an error to fix.
  double ps_d = d0;
  double ps_dd = dd0;
  if (prev_plan_.size() >= 2) {
    size_t j = 0;
    double best_dist = std::numeric_limits<double>::max();
    for (size_t k = 0; k < prev_plan_.size(); ++k) {
      const double dist = std::hypot(prev_plan_[k].x - base.position.x, prev_plan_[k].y - base.position.y);
      if (dist < best_dist) {
        best_dist = dist;
        j = k;
      }
    }
    if (best_dist < 0.5 && std::abs(prev_plan_[j].d - d0) < p_.replan_deviation_m) {
      ps_d = prev_plan_[j].d;
      ps_dd = prev_plan_[j].dd;
    }
  }

  // Lanelet tags under a point (route lanelets only).
  const auto map = map_ready_ ? route_handler_.getLaneletMapPtr() : nullptr;
  const bool have_route = map && route_handler_.isHandlerReady();
  // [REVERSE-FRENET 2026-12-17] A reversed route segment is stored inverted, and ConstLanelet's ==
  // compares the inverted() bit too: the map's own (forward) lanelet never matched it, so on a
  // backward mission no tag (disable_frenet, crossing) was read and the lanelet walls were lost.
  const auto on_route = [&](const lanelet::ConstLanelet & ll) {
    return route_handler_.isRouteLanelet(ll) || route_handler_.isRouteLanelet(ll.invert());
  };
  const auto tag_at = [&](const double x, const double y, const auto & has_tag) {
    if (!have_route) {
      return false;
    }
    const lanelet::BasicPoint2d q(x, y);
    const lanelet::BoundingBox2d bbox(
      lanelet::BasicPoint2d(x - 0.05, y - 0.05), lanelet::BasicPoint2d(x + 0.05, y + 0.05));
    for (const auto & ll : map->laneletLayer.search(bbox)) {
      if (
        has_tag(ll) && on_route(ll) &&
        !boost::geometry::disjoint(q, ll.polygon2d().basicPolygon())) {
        return true;
      }
    }
    return false;
  };
  const auto disable_tag = [](const lanelet::ConstLanelet & ll) {
    return ll.attributeOr("disable_frenet", false);
  };
  // On a pre_road_crossing / road_crossing lanelet the horizon reaches past the end of the
  // crossing, so a shift is chosen against every vehicle on it and held across it.
  const auto locked_at = [&](const geometry_msgs::msg::Point & r) {
    return tag_at(r.x, r.y, disable_tag);
  };
  const auto crossing_tag = [](const lanelet::ConstLanelet & ll) {
    return ll.attributeOr("pre_road_crossing", false) || ll.attributeOr("road_crossing", false);
  };
  double lookahead = p_.lookahead_m;
  double crossing_end = -1.0;
  // [CROSSING-HORIZON 2026-12-14] Triggered by the PATH, not by where base_link stands: a robot
  // waiting at a stop line just before the pre (or with only its bumper on it) must already
  // see the whole crossing.  The first crossing-tagged path point within the normal lookahead
  // switches the extension on; the crossing ends where the path has left the crossing lanelets
  // for kGapTolerance.
  double crossing_entry = -1.0;
  {
    double acc = 0.0;
    double last = -1.0;
    for (size_t i = nearest; i < path.size(); ++i) {
      if (i > nearest) {
        acc += dist2d(path[i - 1].pose, path[i].pose);
      }
      if (acc > p_.lookahead_m) {
        break;
      }
      if (i > nearest && i + 1 < path.size() && acc - last < 0.25) {
        continue;
      }
      last = acc;
      const auto & r = path[i].pose.position;
      if (tag_at(r.x, r.y, crossing_tag)) {
        crossing_entry = acc;
        break;
      }
    }
  }
  if (crossing_entry >= 0.0) {
    constexpr double kGapTolerance = 1.5;
    double acc = 0.0;
    double last = -1.0;
    double out_since = -1.0;
    for (size_t i = nearest; i < path.size(); ++i) {
      if (i > nearest) {
        acc += dist2d(path[i - 1].pose, path[i].pose);
      }
      if (acc > p_.crossing_max_lookahead_m) {
        break;
      }
      if (acc < crossing_entry - 1e-6) {
        continue;  // before the crossing: not "out of it"
      }
      if (acc - last < 0.25) {
        continue;
      }
      last = acc;
      const auto & r = path[i].pose.position;
      if (tag_at(r.x, r.y, crossing_tag)) {
        out_since = -1.0;
        continue;
      }
      if (out_since < 0.0) {
        out_since = acc;
      }
      if (acc - out_since >= kGapTolerance) {
        crossing_end = out_since;
        break;
      }
    }
    if (crossing_end < 0.0 && out_since >= 0.0) {
      crossing_end = out_since;
    }
    if (crossing_end < 0.0) {
      crossing_end = std::min(acc, p_.crossing_max_lookahead_m);
    }
    lookahead = std::max(lookahead, crossing_end + base_to_front_m_ + base_to_rear_m_);
  }
  if ((crossing_end >= 0.0) != on_crossing_) {
    on_crossing_ = crossing_end >= 0.0;
    RCLCPP_INFO(
      get_logger(), "[frenet] %s", on_crossing_ ? "on a road crossing: horizon to its end"
                                                : "off the road crossing: horizon back to normal");
  }

  // Reference from the robot forward, with arc lengths.
  std::vector<size_t> idx;
  std::vector<double> arc;
  {
    double acc = 0.0;
    for (size_t i = nearest; i < path.size(); ++i) {
      if (i > nearest) {
        acc += dist2d(path[i - 1].pose, path[i].pose);
      }
      if (acc > lookahead) {
        break;
      }
      idx.push_back(i);
      arc.push_back(acc);
    }
  }
  if (idx.size() < 3) {
    // The end of the path (the goal): nothing to shift.
    reset_state();
    pub_traj_->publish(pass_through(*msg, 0.0));
    return;
  }
  const double horizon = arc.back();

  // disable_frenet, per path point: those points keep d = 0, a shift eases back before them.
  std::vector<char> locked(idx.size(), 0);
  {
    // Every point is asked (2026-12-14): sampled every 0.2 m, the first point inside a tagged
    // lanelet could take the answer of the one before it and keep its shift.
    for (size_t k = 0; k < idx.size(); ++k) {
      const auto & r = path[idx[k]].pose.position;
      locked[k] = tag_at(r.x, r.y, disable_tag) ? 1 : 0;
    }
    // [DISABLE-FRENET-STRICT 2026-12-14] Path points only (user): base_link standing on a tagged
    // lanelet is not asked about.
  }
  std::vector<std::pair<double, double>> zones;
  for (size_t k = 0; k < idx.size(); ++k) {
    if (!locked[k]) {
      continue;
    }
    if (zones.empty() || k == 0 || !locked[k - 1]) {
      zones.emplace_back(arc[k], arc[k]);
    }
    zones.back().second = arc[k];
  }
  const bool robot_locked = locked[0] != 0;
  if (!zones.empty() != locked_logged_) {
    locked_logged_ = !zones.empty();
    RCLCPP_INFO(
      get_logger(), "[frenet] %s",
      locked_logged_ ? "disable_frenet stretch on the path: no shift on it"
                     : "no disable_frenet stretch ahead any more");
  }

  struct Candidate
  {
    double target{0.0};
    double length{0.0};
    std::vector<geometry_msgs::msg::Pose> poses;
    std::vector<double> s;
    std::vector<double> d;
    double free_until{0.0};
    bool fully_free{false};
    bool wall_ok{true};
    double wall_at{-1.0};  // arc length where the footprint left the lane (log only)
    double cost{0.0};
    std::string blocker;  // what stopped it (source, map position, clearance)
    // Arc length from which this path cannot be driven: getting back to d = 0 before a
    // disable_frenet stretch needs more curvature than allowed.  The robot stops before it.
    double kink_at{std::numeric_limits<double>::infinity()};
    // A wall-ease ramp sharper than the current speed allows: driven at ramp_vmax.
    double ramp_s0{0.0};
    double ramp_s1{-1.0};
    double ramp_vmax{std::numeric_limits<double>::infinity()};
  };

  // Sharper shifts the slower the robot goes, capped by the steering.
  const double speed_now = std::abs(odom_->twist.twist.linear.x);
  const double max_curvature = std::min(
    p_.max_curvature, p_.max_lateral_accel / std::max(0.3 * 0.3, speed_now * speed_now));
  const auto quintic = [&](
                         const double target, const double T, std::vector<double> & d,
                         std::vector<double> & dd) {
    const double D = target - ps_d;
    const double c3 = (20.0 * D - 12.0 * ps_dd * T) / (2.0 * T * T * T);
    const double c4 = (-30.0 * D + 16.0 * ps_dd * T) / (2.0 * T * T * T * T);
    const double c5 = (12.0 * D - 6.0 * ps_dd * T) / (2.0 * T * T * T * T * T);
    double max_curv = 0.0;
    d.assign(idx.size(), target);
    dd.assign(idx.size(), 0.0);
    for (size_t k = 0; k < idx.size(); ++k) {
      const double x = arc[k];
      if (x < T) {
        d[k] = ps_d + ps_dd * x + c3 * x * x * x + c4 * x * x * x * x + c5 * x * x * x * x * x;
        dd[k] = ps_dd + 3.0 * c3 * x * x + 4.0 * c4 * x * x * x + 5.0 * c5 * x * x * x * x;
        const double ddd = 6.0 * c3 * x + 12.0 * c4 * x * x + 20.0 * c5 * x * x * x;
        max_curv = std::max(max_curv, std::abs(ddd));
      }
    }
    return max_curv;
  };
  std::vector<double> lock_d;
  std::vector<double> lock_dd;
  if (!zones.empty()) {
    std::vector<double> lengths = p_.lengths_m;
    lengths.push_back(0.8);
    std::sort(lengths.begin(), lengths.end());
    double chosen = -1.0;
    for (const double cap : {max_curvature, p_.max_curvature}) {
      for (const double L : lengths) {
        if (L < 0.5 || chosen > 0.0) {
          continue;
        }
        std::vector<double> d;
        std::vector<double> dd;
        if (quintic(0.0, L, d, dd) <= cap) {
          chosen = L;
        }
      }
    }
    if (chosen < 0.0) {
      chosen = lengths.front();
    }
    quintic(0.0, chosen, lock_d, lock_dd);
  }
  const double ramp = std::max(0.3, p_.disable_tag_ramp_m);
  const auto smooth = [](double x) {
    x = std::clamp(x, 0.0, 1.0);
    return x * x * x * (10.0 - 15.0 * x + 6.0 * x * x);
  };
  const auto shift_weight = [&](const double s) {
    double w = 1.0;
    for (const auto & [a, b] : zones) {
      if (s >= a - 1e-6 && s <= b + 1e-6) {
        return 0.0;
      }
      if (s < a) {
        const double L = std::min(ramp, a);
        w = std::min(w, L > 1e-3 ? smooth((a - s) / L) : 0.0);
      } else {
        w = std::min(w, smooth((s - b) / ramp));
      }
    }
    return w;
  };
  const auto build = [&](const double target, const double length, Candidate & c) {
    c.target = target;
    c.length = length;
    std::vector<double> dv;
    std::vector<double> ddv;
    const double max_curv = quintic(target, length, dv, ddv);
    if (!zones.empty()) {
      // [DISABLE-FRENET-STRICT 2026-12-14] Every point of a disable_frenet stretch is exactly
      // d = 0; the way back to 0 (the ramp) lies OUTSIDE it, before it.  Only a stretch the path
      // starts in (the robot already on it, shifted) cannot be 0 at once: there d follows the
      // quickest drivable return, lock_d.
      // A candidate does not come back out of the first stretch ahead: from its start on, d = 0.
      // What lies beyond is planned once the robot is on the stretch (start_locked); held to
      // the far side, a shift for an obstacle before a pre had to fit the crossing and the
      // lanelet after it as well, and none did (sim 2026-12-14, prefer_lateral_ratio 1.1 m).
      const bool start_locked = locked[0] != 0;
      double cut = std::numeric_limits<double>::infinity();
      for (size_t z = start_locked ? 1 : 0; z < zones.size(); ++z) {
        cut = zones[z].first;
        break;
      }
      for (size_t k = 0; k < idx.size(); ++k) {
        const bool in_first_zone = start_locked && arc[k] <= zones.front().second + 1e-6;
        if (arc[k] >= cut - 1e-6 || (locked[k] && !in_first_zone)) {
          dv[k] = 0.0;
          continue;
        }
        const double base = start_locked ? lock_d[k] : 0.0;
        const double w = in_first_zone ? 0.0 : shift_weight(arc[k]);
        dv[k] = w * dv[k] + (1.0 - w) * base;
      }
      // A return squeezed into a short ramp may be sharper than the robot can drive: that
      // path is cut there (check() stops the robot before it) instead of kinking into the zone.
      for (size_t k = 1; k + 1 < idx.size(); ++k) {
        const double h1 = arc[k] - arc[k - 1];
        const double h2 = arc[k + 1] - arc[k];
        if (h1 < 1e-3 || h2 < 1e-3 || arc[k] < 0.3) {
          continue;
        }
        const double d2 =
          2.0 * (h1 * dv[k + 1] - (h1 + h2) * dv[k] + h2 * dv[k - 1]) / (h1 * h2 * (h1 + h2));
        if (std::abs(d2) > 1.1 * p_.max_curvature) {
          c.kink_at = arc[k - 1];
          break;
        }
      }
      for (size_t k = 1; k < idx.size(); ++k) {
        const size_t a = k - 1;
        const size_t b = std::min(k + 1, idx.size() - 1);
        const double ds = arc[b] - arc[a];
        ddv[k] = ds > 1e-6 ? (dv[b] - dv[a]) / ds : ddv[k - 1];
      }
    }
    for (size_t k = 0; k < idx.size(); ++k) {
      c.poses.push_back(shifted(path[idx[k]].pose, dv[k], ddv[k]));
      c.s.push_back(arc[k]);
      c.d.push_back(dv[k]);
    }
    return max_curv <= max_curvature && !std::isfinite(c.kink_at);
  };

  // Obstacles: the planning pointcloud (fresh) and the perceived objects as whole shapes.
  const auto grid = grid_;
  const bool grid_ok =
    p_.use_pointcloud && grid && (now - grid->stamp).seconds() <= p_.pointcloud_timeout_sec &&
    (now - grid->stamp).seconds() >= -1.0;
  if (p_.use_pointcloud && !grid_ok) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "[frenet] no fresh obstacle pointcloud: shifts judged on objects only");
  }
  struct ObjShape
  {
    double cx, cy, c, s;
    double hl, hw;
    double r;
    std::vector<std::pair<double, double>> poly;
    double reach{0.0};  // radius around (cx, cy) that holds the whole shape
    std::vector<std::pair<double, double>> world;  // outline in map (box / polygon)
  };
  std::vector<ObjShape> objs;
  if (
    objects_ && (now - objects_at_).seconds() <= p_.objects_timeout_sec &&
    (objects_->header.frame_id == "map" || objects_->header.frame_id.empty())) {
    for (const auto & o : objects_->objects) {
      const auto & op = o.kinematics.initial_pose_with_covariance.pose;
      if (
        std::hypot(
          op.position.x - odom_->pose.pose.position.x,
          op.position.y - odom_->pose.pose.position.y) > lookahead + 5.0) {
        continue;
      }
      ObjShape sh;
      const double yaw = tf2::getYaw(op.orientation);
      sh.cx = op.position.x;
      sh.cy = op.position.y;
      sh.c = std::cos(yaw);
      sh.s = std::sin(yaw);
      sh.hl = o.shape.dimensions.x * 0.5;
      sh.hw = o.shape.dimensions.y * 0.5;
      sh.r = -1.0;
      if (o.shape.type == autoware_perception_msgs::msg::Shape::CYLINDER) {
        sh.r = o.shape.dimensions.x * 0.5;
      } else if (o.shape.type == autoware_perception_msgs::msg::Shape::POLYGON) {
        for (const auto & q : o.shape.footprint.points) {
          sh.poly.emplace_back(q.x, q.y);
        }
        if (sh.poly.size() < 3) {
          continue;
        }
      }
      if (sh.r <= 0.0) {
        std::vector<std::pair<double, double>> local = sh.poly;
        if (local.empty()) {
          local = {{sh.hl, sh.hw}, {-sh.hl, sh.hw}, {-sh.hl, -sh.hw}, {sh.hl, -sh.hw}};
        }
        for (const auto & [lx, ly] : local) {
          sh.world.emplace_back(sh.cx + sh.c * lx - sh.s * ly, sh.cy + sh.s * lx + sh.c * ly);
        }
      }
      sh.reach = sh.r > 0.0 ? sh.r : std::hypot(sh.hl, sh.hw);
      for (const auto & [px, py] : sh.poly) {
        sh.reach = std::max(sh.reach, std::hypot(px, py));
      }
      objs.push_back(std::move(sh));
    }
  }

  // Walls: the drivable area of the behavior path (its left and right bounds).
  std::vector<std::pair<double, double>> drivable;
  for (const auto & q : msg->left_bound) {
    drivable.emplace_back(q.x, q.y);
  }
  for (auto it = msg->right_bound.rbegin(); it != msg->right_bound.rend(); ++it) {
    drivable.emplace_back(it->x, it->y);
  }
  // Walls, preferably: the route lanelets the path runs on, as polygons -- the drivable area of
  // the behavior path is widened on curves by its dynamic expansion, past the lanelets.
  std::vector<lanelet::BasicPolygon2d> lane_polys;
  std::vector<lanelet::Id> lane_ids;
  if (have_route) {
    auto & seen = lane_ids;
    double last = -1e9;
    double acc = 0.0;
    for (size_t i = 0; i < path.size(); ++i) {
      if (i > 0) {
        acc += dist2d(path[i - 1].pose, path[i].pose);
      }
      if (i + 1 < path.size() && acc - last < 0.5) {
        continue;
      }
      last = acc;
      const auto & r = path[i].pose.position;
      const lanelet::BasicPoint2d q(r.x, r.y);
      const lanelet::BoundingBox2d bbox(
        lanelet::BasicPoint2d(r.x - 0.05, r.y - 0.05), lanelet::BasicPoint2d(r.x + 0.05, r.y + 0.05));
      for (const auto & ll : map->laneletLayer.search(bbox)) {
        if (std::find(seen.begin(), seen.end(), ll.id()) != seen.end()) {
          continue;
        }
        if (!on_route(ll)) {
          continue;
        }
        auto poly = ll.polygon2d().basicPolygon();
        if (!boost::geometry::covered_by(q, poly)) {
          continue;
        }
        seen.push_back(ll.id());
        lane_polys.push_back(std::move(poly));
      }
    }
  }
  const bool use_lanelets = !lane_polys.empty();
  const bool have_walls =
    use_lanelets || (msg->left_bound.size() >= 2 && msg->right_bound.size() >= 2);
  const auto inside_polys = [&](const double x, const double y) {
    const lanelet::BasicPoint2d q(x, y);
    for (const auto & poly : lane_polys) {
      if (boost::geometry::covered_by(q, poly)) {
        return true;
      }
    }
    return false;
  };
  // [WALL-RASTER 2026-12-17] (WallRaster): rebuilt when the lanelets change or the robot has
  // moved a quarter of the window from where it was built; filled lazily, cell by cell.
  if (use_lanelets) {
    std::vector<int64_t> ids(lane_ids.begin(), lane_ids.end());
    std::sort(ids.begin(), ids.end());
    auto & wr = wall_raster_;
    // The window holds the horizon (and a footprint) around the robot: ~25 m on a lane, the
    // whole crossing on one.  Off the window the polygons answer, so it only costs time.
    const double need = lookahead + 10.0;
    const double ox = odom_->pose.pose.position.x;
    const double oy = odom_->pose.pose.position.y;
    if (
      wr.cells.empty() || wr.ids != ids || need > wr.half + 1e-6 ||
      std::hypot(ox - wr.cx, oy - wr.cy) > 0.25 * wr.half) {
      const double half = need;
      wr.half = half;
      wr.ids = std::move(ids);
      wr.cx = ox;
      wr.cy = oy;
      wr.x0 = ox - half;
      wr.y0 = oy - half;
      wr.width = wr.height = static_cast<int>(std::ceil(2.0 * half / wr.res));
      wr.cells.assign(static_cast<size_t>(wr.width) * wr.height, WallRaster::kUnknown);
      // Every cell an edge passes through, and its neighbours (an edge only grazing a cell
      // corner between two samples still lies in a neighbour of a sampled cell).
      const double step = 0.5 * wr.res;
      for (const auto & poly : lane_polys) {
        for (size_t i = 0; i < poly.size(); ++i) {
          const auto & a = poly[i];
          const auto & b = poly[(i + 1) % poly.size()];
          const double len = (b - a).norm();
          const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
          for (int j = 0; j <= n; ++j) {
            const lanelet::BasicPoint2d q = a + (b - a) * (static_cast<double>(j) / n);
            const int c = static_cast<int>(std::floor((q.x() - wr.x0) / wr.res));
            const int r = static_cast<int>(std::floor((q.y() - wr.y0) / wr.res));
            for (int dr = -1; dr <= 1; ++dr) {
              for (int dc = -1; dc <= 1; ++dc) {
                const int cc = c + dc;
                const int rr = r + dr;
                if (cc >= 0 && rr >= 0 && cc < wr.width && rr < wr.height) {
                  wr.cells[static_cast<size_t>(rr) * wr.width + cc] = WallRaster::kEdge;
                }
              }
            }
          }
        }
      }
    }
  }
  const auto inside_walls = [&](const double x, const double y) {
    if (use_lanelets) {
      auto & wr = wall_raster_;
      const double fc = std::floor((x - wr.x0) / wr.res);
      const double fr = std::floor((y - wr.y0) / wr.res);
      if (fc < 0.0 || fr < 0.0 || fc >= wr.width || fr >= wr.height) {
        return inside_polys(x, y);
      }
      const int c = static_cast<int>(fc);
      const int r = static_cast<int>(fr);
      auto & v = wr.cells[static_cast<size_t>(r) * wr.width + c];
      if (v == WallRaster::kUnknown) {
        v = inside_polys(wr.x0 + (c + 0.5) * wr.res, wr.y0 + (r + 0.5) * wr.res)
              ? WallRaster::kIn
              : WallRaster::kOut;
      }
      if (v == WallRaster::kEdge) {
        return inside_polys(x, y);
      }
      return v == WallRaster::kIn;
    }
    return point_in_polygon(drivable, x, y);
  };

  // Exact distances: point -> footprint rectangle, outline -> outline.
  const auto seg_dist = [](
                          const double px, const double py, const double ax, const double ay,
                          const double bx, const double by) {
    const double vx = bx - ax;
    const double vy = by - ay;
    const double l2 = vx * vx + vy * vy;
    const double t = l2 > 1e-12 ? std::clamp(((px - ax) * vx + (py - ay) * vy) / l2, 0.0, 1.0) : 0.0;
    return std::hypot(px - (ax + t * vx), py - (ay + t * vy));
  };
  const auto segs_cross = [](
                            const std::pair<double, double> & a, const std::pair<double, double> & b,
                            const std::pair<double, double> & c, const std::pair<double, double> & d) {
    const auto orient = [](const auto & p, const auto & q, const auto & r) {
      return (q.first - p.first) * (r.second - p.second) - (q.second - p.second) * (r.first - p.first);
    };
    const double o1 = orient(a, b, c);
    const double o2 = orient(a, b, d);
    const double o3 = orient(c, d, a);
    const double o4 = orient(c, d, b);
    return ((o1 > 0) != (o2 > 0)) && ((o3 > 0) != (o4 > 0));
  };
  const auto poly_dist = [&](
                           const std::vector<std::pair<double, double>> & A,
                           const std::vector<std::pair<double, double>> & B) {
    for (size_t i = 0; i < A.size(); ++i) {
      for (size_t j = 0; j < B.size(); ++j) {
        if (segs_cross(A[i], A[(i + 1) % A.size()], B[j], B[(j + 1) % B.size()])) {
          return 0.0;
        }
      }
    }
    if (point_in_polygon(B, A[0].first, A[0].second) || point_in_polygon(A, B[0].first, B[0].second)) {
      return 0.0;
    }
    double d = std::numeric_limits<double>::max();
    for (size_t i = 0; i < A.size(); ++i) {
      for (size_t j = 0; j < B.size(); ++j) {
        const auto & b0 = B[j];
        const auto & b1 = B[(j + 1) % B.size()];
        const auto & a0 = A[i];
        const auto & a1 = A[(i + 1) % A.size()];
        d = std::min(d, seg_dist(a0.first, a0.second, b0.first, b0.second, b1.first, b1.second));
        d = std::min(d, seg_dist(b0.first, b0.second, a0.first, a0.second, a1.first, a1.second));
      }
    }
    return d;
  };
  // What the last hit was: for the log, so a stop can be traced to a point or an object.
  std::string last_hit;
  const auto describe = [&](const char * src, const double x, const double y, const double gap) {
    std::ostringstream o;
    o << std::fixed << std::setprecision(2) << src << "@(" << x << "," << y << ") gap " << gap;
    last_hit = o.str();
  };
  // An obstacle closer than `margin` to the footprint at pose p.
  const auto footprint_hits = [&](const geometry_msgs::msg::Pose & p, const double margin) {
    const double yaw = tf2::getYaw(p.orientation);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);
    const double hw = vehicle_width_m_ * 0.5;
    const double front = lead_m;
    const double rear = trail_m;
    std::vector<std::pair<double, double>> fp;
    for (const auto & [lon, lat] : std::initializer_list<std::pair<double, double>>{
           {front, hw}, {-rear, hw}, {-rear, -hw}, {front, -hw}}) {
      fp.emplace_back(p.position.x + cy * lon - sy * lat, p.position.y + sy * lon + cy * lat);
    }
    double xmin = fp[0].first, xmax = xmin, ymin = fp[0].second, ymax = ymin;
    for (const auto & [x, y] : fp) {
      xmin = std::min(xmin, x);
      xmax = std::max(xmax, x);
      ymin = std::min(ymin, y);
      ymax = std::max(ymax, y);
    }
    const double m2 = margin * margin;
    if (
      grid_ok && grid->any_in(
                   xmin - margin, ymin - margin, xmax + margin, ymax + margin,
                   [&](const float fx, const float fy) {
                     const double dx = fx - p.position.x;
                     const double dy = fy - p.position.y;
                     const double lon = cy * dx + sy * dy;
                     const double lat = -sy * dx + cy * dy;
                     const double ex = std::max({-rear - lon, 0.0, lon - front});
                     const double ey = std::max(std::abs(lat) - hw, 0.0);
                     if (ex * ex + ey * ey < m2) {
                       describe("point", fx, fy, std::hypot(ex, ey));
                       return true;
                     }
                     return false;
                   })) {
      return true;
    }
    const double fcx = 0.5 * (xmin + xmax);
    const double fcy = 0.5 * (ymin + ymax);
    const double fr = 0.5 * std::hypot(xmax - xmin, ymax - ymin);
    for (const auto & o : objs) {
      if (std::hypot(o.cx - fcx, o.cy - fcy) > fr + o.reach + margin) {
        continue;
      }
      if (o.r > 0.0) {
        const double lon = cy * (o.cx - p.position.x) + sy * (o.cy - p.position.y);
        const double lat = -sy * (o.cx - p.position.x) + cy * (o.cy - p.position.y);
        const double ex = std::max({-rear - lon, 0.0, lon - front});
        const double ey = std::max(std::abs(lat) - hw, 0.0);
        if (std::hypot(ex, ey) < o.r + margin) {
          describe("object(cyl)", o.cx, o.cy, std::hypot(ex, ey) - o.r);
          return true;
        }
        continue;
      }
      const double gap = poly_dist(fp, o.world);
      if (gap < margin) {
        describe("object", o.cx, o.cy, gap);
        return true;
      }
    }
    return false;
  };
  // The footprint (grown by wall_margin) leaves the drivable area at pose p.
  const auto leaves_lane = [&](const geometry_msgs::msg::Pose & p) {
    if (!have_walls) {
      return false;
    }
    const double yaw = tf2::getYaw(p.orientation);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);
    const double hw = vehicle_width_m_ * 0.5 + p_.wall_margin_m;
    const double front = lead_m + p_.wall_margin_m;
    const double rear = trail_m + p_.wall_margin_m;
    const auto out = [&](const double lon, const double lat) {
      return !inside_walls(p.position.x + cy * lon - sy * lat, p.position.y + sy * lon + cy * lat);
    };
    // The whole outline, corners included, every <= 0.1 m.
    constexpr double kEdgeStep = 0.1;
    const int n_lon = std::max(1, static_cast<int>(std::ceil((front + rear) / kEdgeStep)));
    for (int i = 0; i <= n_lon; ++i) {
      const double lon = -rear + (front + rear) * i / n_lon;
      if (out(lon, hw) || out(lon, -hw)) {
        return true;
      }
    }
    const int n_lat = std::max(1, static_cast<int>(std::ceil(2.0 * hw / kEdgeStep)));
    for (int i = 1; i < n_lat; ++i) {
      const double lat = -hw + 2.0 * hw * i / n_lat;
      if (out(front, lat) || out(-rear, lat)) {
        return true;
      }
    }
    return false;
  };
  // [WALL-CACHE 2026-12-17] The same pose is asked many times a cycle: past their transition, the
  // candidates of one target (one per transition length) share their poses, and a narrow place
  // asks every candidate again.  Answers kept per path point and exact pose (bit for bit).
  struct PoseKey
  {
    size_t k;
    double x, y, qz, qw;
    bool operator==(const PoseKey & o) const
    {
      return k == o.k && x == o.x && y == o.y && qz == o.qz && qw == o.qw;
    }
  };
  struct PoseKeyHash
  {
    size_t operator()(const PoseKey & q) const
    {
      size_t h = std::hash<size_t>{}(q.k);
      for (const double v : {q.x, q.y, q.qz, q.qw}) {
        h ^= std::hash<double>{}(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
      }
      return h;
    }
  };
  std::unordered_map<PoseKey, bool, PoseKeyHash> lane_cache;
  const auto leaves_lane_at = [&](const size_t k, const geometry_msgs::msg::Pose & p) {
    if (p.orientation.x != 0.0 || p.orientation.y != 0.0) {
      return leaves_lane(p);  // not a planar pose built here: not cached
    }
    const PoseKey key{k, p.position.x, p.position.y, p.orientation.z, p.orientation.w};
    const auto it = lane_cache.find(key);
    if (it != lane_cache.end()) {
      return it->second;
    }
    const bool out = leaves_lane(p);
    lane_cache.emplace(key, out);
    return out;
  };
  // [WALL-EASE 2026-12-14] A shift is held at its offset to the end of the horizon.  When that
  // held offset leaves the lane only well after the shift is complete -- the path itself swings
  // over there (prefer_lateral_ratio right after a crossing: 1.5 m, sim 2026-12-14) -- the shift
  // eases back to 0 before that place instead of the whole candidate being thrown away; its
  // obstacles are then checked on the eased shape.  A shift that leaves the lane while shifting
  // is still refused.
  const auto ease_before_wall = [&](Candidate & c) {
    if (std::abs(c.target) < 1e-6 || c.poses.size() < 3) {
      return;
    }
    double wall_s = -1.0;
    double last = -1e9;
    for (size_t k = 0; k < c.poses.size(); ++k) {
      if (c.s[k] < c.length + 0.5 || locked[k]) {
        continue;
      }
      if (k + 1 < c.poses.size() && c.s[k] - last < 0.5) {
        continue;
      }
      last = c.s[k];
      if (leaves_lane_at(k, c.poses[k])) {
        wall_s = c.s[k];
        break;
      }
    }
    if (wall_s < 0.0) {
      return;
    }
    const double end = wall_s - 0.5;  // back at 0 half a metre before the place
    const double room = end - c.length;
    // [RAMP-CURVATURE 2026-12-17] A smoothstep of height A over L peaks at 10/sqrt(3) A / L^2.
    // Squeezed into the room left before a narrowing, the ramp had been as short as 1 m (0.8 m
    // of offset: ~4.6 1/m) -- the robot could not follow it, was still shifted at the wall and
    // stopped for stuck recovery (sim B1Ra, backing up).  Now the ramp is as long as the
    // current speed's cap wants (max_curvature, as build()) where the room allows, and never
    // sharper than the steering cap (p_.max_curvature); a ramp sharper than the speed allows
    // gets its own speed limit (kappa v^2 <= max_lateral_accel), so the robot slows for it in
    // time instead of meeting it too fast.  Holding it to the speed cap alone left no ramp at
    // speed, and the robot stopped shifted right at the narrowing (sim B1Rb).  With no room
    // even for the steering cap the wall test refuses the shift.
    double amp = 0.0;
    for (size_t k = 0; k < c.d.size(); ++k) {
      if (c.s[k] >= c.length - 1e-6 && c.s[k] <= end + 1e-6) {
        amp = std::max(amp, std::abs(c.d[k]));
      }
    }
    const double c_peak = 10.0 / std::sqrt(3.0);
    const double l_soft = std::sqrt(c_peak * amp / std::max(1e-3, max_curvature));
    const double l_hard = std::sqrt(c_peak * amp / std::max(1e-3, p_.max_curvature));
    const double l_first = std::max({std::min(std::max(ramp, l_soft), room), l_hard, 1.0});
    if (l_first > room + 1e-6) {
      return;  // no room to ease within the cap: the wall test refuses it
    }
    // [REVERSE-FRENET 2026-12-17] The ease ramp is disable_tag_ramp_m first (as before); when that
    // one leaves the lane itself, longer ones up to the longest transition length are tried.
    // Backing up, the nose trails 0.9 m behind base_link and swings out on a short ramp (sim
    // R1: a 3 m ramp before a 2.5 -> 2.0 m narrowing was refused, a 6 m one fits).
    std::vector<double> ramps{l_first};
    for (const double l : p_.lengths_m) {
      if (l > ramps.back() + 1e-6 && l <= room + 1e-6) {
        ramps.push_back(l);
      }
    }
    const std::vector<double> d_orig = c.d;
    const std::vector<geometry_msgs::msg::Pose> poses_orig = c.poses;
    for (size_t r = 0; r < ramps.size(); ++r) {
      const double L = ramps[r];
      c.d = d_orig;
      c.poses = poses_orig;
      const double kappa = c_peak * amp / (L * L);
      c.ramp_s0 = end - L;
      c.ramp_s1 = end;
      c.ramp_vmax = kappa > max_curvature + 1e-6
                      ? std::sqrt(p_.max_lateral_accel / kappa)
                      : std::numeric_limits<double>::infinity();
      for (size_t k = 0; k < c.poses.size(); ++k) {
        if (c.s[k] > end - L) {
          c.d[k] *= smooth((end - c.s[k]) / L);
        }
      }
      bool out = false;
      double last_out = -1e9;
      for (size_t k = 0; k < c.poses.size(); ++k) {
        if (c.s[k] <= end - L - 1e-6) {
          continue;
        }
        const size_t a = k > 0 ? k - 1 : 0;
        const size_t b = std::min(k + 1, c.poses.size() - 1);
        const double ds = c.s[b] - c.s[a];
        const double dd = ds > 1e-6 ? (c.d[b] - c.d[a]) / ds : 0.0;
        c.poses[k] = shifted(path[idx[k]].pose, c.d[k], dd);
        if (
          !out && r + 1 < ramps.size() && c.s[k] <= end + 1e-6 && !locked[k] &&
          c.s[k] - last_out >= 0.25) {
          last_out = c.s[k];
          out = leaves_lane_at(k, c.poses[k]);
        }
      }
      if (!out) {
        return;  // this ramp stays in the lane (or it is the last one: the wall test judges it)
      }
    }
  };
  const auto check = [&](Candidate & c, const double margin_new) {
    // The shift in hand holds down to hold_margin_m: object noise does not flip it to blocked
    // and back (sim big_car7: stop-go).  A new shift needs the full margin.
    // [HOLD-MARGIN 2026-12-22 user] hold_margin_m on its own, no longer floored at
    // narrow_margin_m: passing a pedestrian, tracking ate the 0.11 m planned clearance down to
    // 0.05 m, every shift then read blocked under the 0.07 floor for one cycle, and the robot
    // braked at every pass although obstacle_stop (0.02 m) saw nothing to stop for.
    const double margin = std::abs(c.target - target_d_) < 1e-3
                            ? std::min(margin_new, p_.hold_margin_m)
                            : margin_new;
    c.free_until = horizon;
    c.fully_free = true;
    c.wall_ok = true;
    const bool trusted = std::abs(c.target) < 1e-6;
    double last_checked = -1.0;
    // [TRACKING-LAG 2026-12-22] Where the robot really drives: it starts at its own offset d0
    // (the plan starts on the last plan, up to replan_deviation_m away) and closes on the plan
    // over ~tracking_lag_m.  Passing a pedestrian (hibikino), the robot ran 0.13 m behind a
    // 0.9 m shift: the 0.12 m planned clearance was gone and obstacle_stop (0.02 m) stopped it.
    // The clearance is now required on the plan and on this lagged path both.
    double d_lag = d0;
    for (size_t k = 0; k < c.poses.size(); ++k) {
      if (p_.tracking_lag_m > 1e-3 && k > 0) {
        const double ds = std::max(0.0, c.s[k] - c.s[k - 1]);
        d_lag += (c.d[k] - d_lag) * (1.0 - std::exp(-ds / p_.tracking_lag_m));
      }
      if (c.fully_free && c.s[k] >= c.kink_at) {
        c.free_until = c.kink_at;
        c.fully_free = false;
        c.blocker = "disable_frenet: no room to be back at d=0 before the tagged lanelet";
        return;
      }
      if (c.s[k] < 0.3) {
        continue;  // the ground the robot already stands on
      }
      if (k + 1 < c.poses.size() && c.s[k] - last_checked < 0.5) {
        continue;  // the footprint is ~1.2 m long: every 0.5 m covers the path
      }
      last_checked = c.s[k];
      bool hit = c.fully_free && footprint_hits(c.poses[k], margin);
      if (
        c.fully_free && !hit && p_.tracking_lag_m > 1e-3 && !locked[k] &&
        std::abs(d_lag - c.d[k]) > 0.02) {
        const size_t a = k > 0 ? k - 1 : 0;
        const size_t b = std::min(k + 1, c.poses.size() - 1);
        const double ds = c.s[b] - c.s[a];
        const double dd = ds > 1e-6 ? (c.d[b] - c.d[a]) / ds : 0.0;
        hit = footprint_hits(shifted(path[idx[k]].pose, d_lag, dd), margin);
        if (hit) {
          last_hit += " [lagged d " + std::to_string(d_lag).substr(0, 5) + "]";
        }
      }
      // ... and the robot running ahead of the plan by tracking_lag_m: the controller cuts in
      // early on a shift back to the centre (sim hibikino: back from -1.0 m with the pedestrian
      // still alongside, gap -0.01 m one cycle after the shift had been clear at 0.12 m).
      if (c.fully_free && !hit && p_.tracking_lag_m > 1e-3 && !locked[k]) {
        size_t j = k;
        while (j + 1 < c.s.size() && c.s[j] < c.s[k] + p_.tracking_lag_m) {
          ++j;
        }
        const double d_lead = c.d[j];
        if (std::abs(d_lead - c.d[k]) > 0.02) {
          const size_t b = std::min(j + 1, c.poses.size() - 1);
          const double ds = c.s[b] - c.s[j > 0 ? j - 1 : 0];
          const double dd = ds > 1e-6 ? (c.d[b] - c.d[j > 0 ? j - 1 : 0]) / ds : 0.0;
          hit = footprint_hits(shifted(path[idx[k]].pose, d_lead, dd), margin);
          if (hit) {
            last_hit += " [leading d " + std::to_string(d_lead).substr(0, 5) + "]";
          }
        }
      }
      if (hit) {
        c.free_until = c.s[k];
        c.fully_free = false;
        std::ostringstream o;
        o << std::fixed << std::setprecision(2) << last_hit << " (margin " << margin << ", pose d "
          << c.d[k] << ")";
        c.blocker = o.str();
      }
      if (!trusted && !locked[k] && c.s[k] <= c.free_until && leaves_lane_at(k, c.poses[k])) {
        c.wall_ok = false;
        c.wall_at = c.s[k];
        return;
      }
      if (!c.fully_free) {
        return;
      }
    }
  };
  const auto side_of = [](const double t) { return t > 0.05 ? 1 : (t < -0.05 ? -1 : 0); };

  // How far the path itself is free: an obstacle close enough to commit to a side for?
  bool commit_ok = false;
  for (auto it = p_.lengths_m.rbegin(); it != p_.lengths_m.rend(); ++it) {
    Candidate probe;
    if (*it < 0.5 || !build(0.0, std::min(*it, std::max(horizon, 0.5)), probe)) {
      continue;
    }
    check(probe, p_.margin_m);
    const double commit_dist =
      crossing_end >= 0.0 ? std::max(p_.commit_dist_m, horizon) : p_.commit_dist_m;
    commit_ok = !probe.fully_free && probe.free_until <= commit_dist;
    break;
  }
  if (robot_locked) {
    side_ = 0;
  }
  if (!commit_ok && side_ != 0 && std::abs(d0) < 0.15) {
    side_ = 0;
  }

  std::vector<Candidate> candidates;
  const double ostep = std::max(0.05, p_.offset_step_m);
  const int n_side = static_cast<int>(std::round(p_.max_offset_m / ostep));
  for (int j = -n_side; j <= n_side; ++j) {
    const double target = j * ostep;
    for (const double length : p_.lengths_m) {
      if (length < 0.5) {
        continue;
      }
      Candidate c;
      if (!build(target, std::min(length, std::max(horizon, 0.5)), c)) {
        continue;
      }
      ease_before_wall(c);
      check(c, p_.margin_m);
      c.cost = p_.w_offset * std::abs(target) + p_.w_change * std::abs(target - target_d_) +
               p_.w_length / length;
      candidates.push_back(std::move(c));
    }
  }
  // The side committed to is only kept while the obstacle stays off it: when the cheapest clear
  // shift on that side lies further out than the shift in hand, the obstacle is pushing into the
  // side being passed on (it moves along with the robot) -- the side is released so that the path
  // can come back to the original path or cross over, instead of following it out to the lane bound.
  if (side_ != 0) {
    const Candidate * same = nullptr;
    for (const auto & c : candidates) {
      if (
        c.fully_free && c.wall_ok && side_of(c.target) == side_ && (!same || c.cost < same->cost)) {
        same = &c;
      }
    }
    // Pushed: the shift in hand is no longer clear and the cheapest clear one on the side lies
    // further out -- for side_release_time_s on end, so that object noise does not release it
    // (robot log 2026-12-11: released and re-committed nearly every cycle).
    bool in_hand_clear = false;
    for (const auto & c : candidates) {
      if (c.fully_free && c.wall_ok && std::abs(c.target - target_d_) < 1e-3) {
        in_hand_clear = true;
        break;
      }
    }
    const bool pushed = !in_hand_clear && same &&
                        std::abs(same->target) > std::abs(target_d_) + p_.side_release_push_m;
    if (!pushed) {
      pushed_since_.reset();
    } else if (!pushed_since_) {
      pushed_since_ = now;
    } else if ((now - *pushed_since_).seconds() >= p_.side_release_time_s) {
      RCLCPP_INFO(
        get_logger(), "[frenet] obstacle moving into the %s side: side released",
        side_ > 0 ? "left" : "right");
      side_ = 0;
      pushed_since_.reset();
    }
  }
  if (side_ != 0 && commit_ok) {
    for (auto & c : candidates) {
      if (side_of(c.target) == -side_) {
        c.cost += p_.w_side_flip;
      }
    }
  }
  // A narrow place: nothing free at the comfort margin -- judge again at the narrow margin.
  if (std::none_of(candidates.begin(), candidates.end(), [](const auto & c) {
        return c.fully_free && c.wall_ok;
      })) {
    for (auto & c : candidates) {
      check(c, p_.narrow_margin_m);
    }
  }
  const Candidate * best = nullptr;
  for (const auto & c : candidates) {
    if (c.fully_free && c.wall_ok && (!best || c.cost < best->cost)) {
      best = &c;
    }
  }
  // Keep the shift in hand while it is clear; easing back toward the path is always allowed.
  if (best && std::abs(best->target - target_d_) > 1e-3) {
    const Candidate * current = nullptr;
    for (const auto & c : candidates) {
      if (
        c.fully_free && c.wall_ok && std::abs(c.target - target_d_) < 1e-3 &&
        (!current || c.cost < current->cost)) {
        current = &c;
      }
    }
    const bool easing_back = side_of(best->target) != -side_of(target_d_) &&
                             std::abs(best->target) < std::abs(target_d_);
    if (current && !easing_back && best->cost + p_.switch_margin > current->cost) {
      best = current;
    }
  }
  const bool fully_free = best != nullptr;
  if (!best) {
    std::ostringstream why;
    why << std::fixed << std::setprecision(2);
    for (int j = -n_side; j <= n_side; j += 2) {
      const double t = j * ostep;
      const Candidate * b = nullptr;
      for (const auto & c : candidates) {
        if (std::abs(c.target - t) < 1e-3 && (!b || c.free_until > b->free_until)) {
          b = &c;
        }
      }
      if (b) {
        why << " " << t << ":" << b->free_until;
        if (!b->wall_ok) {
          why << "W@" << b->wall_at;
        }
      }
    }
    std::string held_by;
    std::string zero_by;
    for (const auto & c : candidates) {
      if (std::abs(c.target - target_d_) < 1e-3 && held_by.empty() && !c.blocker.empty()) {
        held_by = c.blocker;
      }
      if (std::abs(c.target) < 1e-3 && zero_by.empty() && !c.blocker.empty()) {
        zero_by = c.blocker;
      }
    }
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "[frenet] no shift is clear (horizon %.1f m, %zu objects, start d %.2f); free_until per "
      "offset:%s | in hand %.2f blocked by %s | d=0 blocked by %s",
      horizon, objs.size(), ps_d, why.str().c_str(), target_d_, held_by.empty() ? "-" : held_by.c_str(),
      zero_by.empty() ? "-" : zero_by.c_str());
    for (const auto & c : candidates) {
      if (!c.wall_ok) {
        continue;
      }
      if (
        !best || c.free_until > best->free_until + 0.25 ||
        (std::abs(c.free_until - best->free_until) <= 0.25 && c.cost < best->cost)) {
        best = &c;
      }
    }
  }
  Candidate fallback;
  if (!best) {
    // Every shift leaves the lane (or none is buildable): the path itself, stopped short.
    build(0.0, std::max(0.5, std::min(p_.lengths_m.back(), std::max(horizon, 0.5))), fallback);
    check(fallback, p_.margin_m);
    best = &fallback;
  }
  if (!fully_free != blocked_logged_) {
    blocked_logged_ = !fully_free;
    RCLCPP_INFO(
      get_logger(), "[frenet] %s", blocked_logged_ ? "blocked ahead: stopping short"
                                                   : "a shift is clear again");
  }
  const double stop_at = best->free_until - p_.stop_gap_m;
  if (std::abs(best->target - target_d_) > 1e-3) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 500, "[frenet] shift %.2f m over %.1f m (robot at %.2f m)%s",
      best->target, best->length, d0, fully_free ? "" : " -- blocked ahead, stopping short");
  }
  target_d_ = best->target;
  prev_plan_.clear();
  for (size_t k = 0; k < best->poses.size(); ++k) {
    const size_t a = k > 0 ? k - 1 : k;
    const size_t b = std::min(k + 1, best->poses.size() - 1);
    const double ds = best->s[b] - best->s[a];
    const auto & r = path[idx[k]].pose.position;
    prev_plan_.push_back({r.x, r.y, best->d[k], ds > 1e-6 ? (best->d[b] - best->d[a]) / ds : 0.0});
  }
  // Blocked: the fallback is a stop, not a pass -- it does not commit a side (it flip-flopped).
  if (fully_free && side_of(best->target) != 0 && commit_ok) {
    if (side_ != side_of(best->target)) {
      RCLCPP_INFO(
        get_logger(), "[frenet] passing on the %s", best->target > 0.0 ? "left" : "right");
    }
    side_ = side_of(best->target);
  } else if (side_ != 0 && std::abs(d0) < 0.15) {
    side_ = 0;
  }

  // Output: a few metres of the path behind the robot (at its offset), the chosen shift, then
  // the rest of the path held at the shift's end offset.  Velocities are the behavior path's,
  // capped into the stop when blocked.
  Trajectory traj;
  traj.header = msg->header;
  const double decel = std::max(0.1, p_.stop_decel);
  const auto vel_at = [&](const size_t i, const double s) {
    double v = path[i].longitudinal_velocity_mps;
    if (!fully_free) {
      // On the magnitude: a backward velocity is negative (std::min kept it at full speed).
      const double sign = v < 0.0 ? -1.0 : 1.0;
      v = sign * (s > stop_at ? 0.0
                              : std::min(std::abs(v), std::sqrt(2.0 * decel * std::max(0.0, stop_at - s))));
    }
    return v;
  };
  {
    size_t first = nearest;
    double back = 0.0;
    while (first > 0 && back < p_.back_length_m) {
      back += dist2d(path[first - 1].pose, path[first].pose);
      --first;
    }
    for (size_t i = first; i < nearest; ++i) {
      TrajectoryPoint tp;
      // disable_frenet holds behind the robot too: every point on a tagged lanelet is d = 0.
      tp.pose = locked_at(path[i].pose.position) ? path[i].pose : shifted(path[i].pose, ps_d, 0.0);
      tp.longitudinal_velocity_mps = vel_at(i, 0.0);
      traj.points.push_back(tp);
    }
  }
  for (size_t k = 0; k < best->poses.size(); ++k) {
    TrajectoryPoint tp;
    tp.pose = best->poses[k];
    double v = vel_at(idx[k], best->s[k]);
    if (best->s[k] >= best->ramp_s0 && best->s[k] <= best->ramp_s1) {
      v = (v < 0.0 ? -1.0 : 1.0) * std::min(std::abs(v), best->ramp_vmax);
    }
    tp.longitudinal_velocity_mps = static_cast<float>(v);
    traj.points.push_back(tp);
  }
  {
    // The tail beyond the horizon is held at the shift's end offset -- and eased back to the path
    // before the first place where that offset would leave the lane.
    const double d_end = best->d.empty() ? 0.0 : best->d.back();
    const double s0 = best->s.empty() ? 0.0 : best->s.back();
    std::vector<double> tail_s;
    {
      double acc = s0;
      for (size_t i = idx.back() + 1; i < path.size(); ++i) {
        acc += dist2d(path[i - 1].pose, path[i].pose);
        tail_s.push_back(acc);
      }
    }
    double tail_out = std::numeric_limits<double>::max();
    if (std::abs(d_end) > 1e-3) {
      double last = -1e9;
      for (size_t k = 0; k < tail_s.size(); ++k) {
        const size_t i = idx.back() + 1 + k;
        // disable_frenet: every point (a 0.5 m stride let the first ~0.5 m of a pre keep the
        // shift, sim 2026-12-14); the lane test may skip.
        const bool locked_here = locked_at(path[i].pose.position);
        if (!locked_here && k + 1 < tail_s.size() && tail_s[k] - last < 0.5) {
          continue;
        }
        last = tail_s[k];
        if (!locked_here && !leaves_lane(shifted(path[i].pose, d_end, 0.0))) {
          continue;
        }
        tail_out = tail_s[k];
        break;
      }
    }
    for (size_t i = idx.back() + 1; i < path.size(); ++i) {
      const double s = tail_s[i - idx.back() - 1];
      double d_tail = d_end;
      if (tail_out < std::numeric_limits<double>::max()) {
        // [RAMP-CURVATURE 2026-12-17] Held to the curvature cap like the shifts: squeezed to
        // 0.3 m, this tail ramp kinked the trajectory at the end of the horizon (sim B1).
        const double l_curv =
          std::sqrt(10.0 / std::sqrt(3.0) * std::abs(d_end) / std::max(1e-3, max_curvature));
        const double L = std::max({0.3, std::min(ramp, tail_out - s0), l_curv});
        const double tail_end = std::max(tail_out, s0 + L);
        d_tail = d_end * smooth((tail_end - s) / L);
      }
      TrajectoryPoint tp;
      tp.pose = shifted(path[i].pose, d_tail, 0.0);
      tp.longitudinal_velocity_mps = static_cast<float>(vel_at(i, s));
      traj.points.push_back(tp);
    }
  }
  if (flip_yaw) {
    for (auto & tp : traj.points) {
      tp.pose = turned(tp.pose);
    }
  }
  pub_traj_->publish(traj);

  std::optional<geometry_msgs::msg::Pose> stop_pose;
  if (!fully_free) {
    for (size_t k = 0; k < best->poses.size(); ++k) {
      if (best->s[k] >= stop_at) {
        stop_pose = best->poses[k];
        break;
      }
    }
  }
  publish_debug(traj, fully_free, stop_pose);

  const double ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
  if (ms > 80.0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "[frenet] cycle took %.0f ms (%zu candidates)", ms,
      candidates.size());
  }
}

void FrenetShiftPlannerNode::publish_debug(
  const Trajectory & traj, const bool free, const std::optional<geometry_msgs::msg::Pose> stop)
{
  if (pub_debug_->get_subscription_count() == 0) {
    return;
  }
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker line;
  line.header = traj.header;
  line.ns = "frenet_path";
  line.id = 0;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;
  line.scale.x = 0.08;
  line.color.a = 0.9;
  line.color.r = free ? 0.1 : 1.0;
  line.color.g = free ? 0.9 : 0.2;
  line.color.b = 0.2;
  line.pose.orientation.w = 1.0;
  for (const auto & p : traj.points) {
    line.points.push_back(p.pose.position);
  }
  arr.markers.push_back(line);
  visualization_msgs::msg::Marker wall;
  wall.header = traj.header;
  wall.ns = "frenet_stop";
  wall.id = 0;
  wall.type = visualization_msgs::msg::Marker::CUBE;
  wall.action = stop ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
  if (stop) {
    wall.pose = *stop;
    wall.scale.x = 0.1;
    wall.scale.y = vehicle_width_m_ + 0.4;
    wall.scale.z = 1.0;
    wall.color.a = 0.6;
    wall.color.r = 1.0;
  }
  arr.markers.push_back(wall);
  pub_debug_->publish(arr);
}

}  // namespace autoware::frenet_shift_planner

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::frenet_shift_planner::FrenetShiftPlannerNode)
