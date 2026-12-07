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

#include "autoware/motion_velocity_aeb_v2_stop_module/aeb_v2_ros.hpp"

#include <autoware_utils_rclcpp/parameter.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>

namespace autoware::motion_velocity_planner::aeb_v2
{

namespace
{
OdometryPathMode parse_mode(const std::string & s, bool * ok = nullptr)
{
  if (ok) *ok = true;
  if (s == "off") return OdometryPathMode::OFF;
  if (s == "always") return OdometryPathMode::ALWAYS;
  if (s != "gated" && ok) *ok = false;
  return OdometryPathMode::GATED;
}

bool valid(const Params & p)
{
  return p.half_width > 0.0 && p.lateral_margin >= 0.0 && p.a_brake > 0.0 &&
         p.stop_decel > 0.0 && p.min_length > 0.0 && p.max_length >= p.min_length &&
         p.path_step > 0.0 && p.min_points >= 1 && p.on_frames >= 1 && p.window_frames >= p.on_frames &&
         p.max_height > p.min_height && p.cluster_tolerance > 0.0 && p.cluster_margin >= 0.0 &&
         p.max_curvature > 0.0 && p.release_memory_time >= 0.0 && p.hold_margin >= 0.0;
}
}  // namespace

Params load_params(rclcpp::Node & node, const std::string & ns)
{
  using autoware_utils_rclcpp::get_or_declare_parameter;
  const auto d = [&](const std::string & n) { return get_or_declare_parameter<double>(node, ns + "." + n); };
  const auto i = [&](const std::string & n) {
    return static_cast<int>(get_or_declare_parameter<int64_t>(node, ns + "." + n));
  };
  Params p;
  p.lateral_margin = d("lateral_margin");
  p.t_latency = d("zone.t_latency");
  p.a_brake = d("zone.a_brake");
  p.length_margin = d("zone.length_margin");
  p.min_length = d("zone.min_length");
  p.max_length = d("zone.max_length");
  p.path_step = d("zone.path_step");
  p.min_height = d("pointcloud.min_height");
  p.min_cluster_top = d("pointcloud.min_cluster_top");
  p.max_height = d("pointcloud.max_height");
  p.cluster_tolerance = d("pointcloud.cluster_tolerance");
  p.cluster_margin = d("pointcloud.cluster_margin");
  p.min_points = i("pointcloud.min_points");
  p.cloud_timeout = d("pointcloud.timeout");
  p.on_frames = i("decision.on_frames");
  p.window_frames = i("decision.window_frames");
  p.instant_points = i("decision.instant_points");
  p.release_time = d("decision.release_time");
  p.release_memory_time = d("decision.release_memory_time");
  p.hold_margin = d("decision.hold_margin");
  p.min_speed = d("decision.min_speed");
  p.stop_decel = d("stop_point.deceleration");
  p.stop_margin = d("stop_point.margin");
  p.min_stop_distance = d("stop_point.min_distance");
  p.path_timeout = d("mpc_path.timeout");
  p.odometry_path_mode = parse_mode(get_or_declare_parameter<std::string>(node, ns + ".odometry_path.mode"));
  p.yaw_rate_error_th = d("odometry_path.yaw_rate_error_th");
  p.lateral_deviation_th = d("odometry_path.lateral_deviation_th");
  p.fault_duration = d("odometry_path.fault_duration");
  p.fault_hold_time = d("odometry_path.fault_hold_time");
  return p;
}

bool update_params(
  const std::vector<rclcpp::Parameter> & parameters, const std::string & ns, Params & out)
{
  Params p = out;
  const std::map<std::string, double *> doubles{
    {"lateral_margin", &p.lateral_margin},
    {"zone.t_latency", &p.t_latency},
    {"zone.a_brake", &p.a_brake},
    {"zone.length_margin", &p.length_margin},
    {"zone.min_length", &p.min_length},
    {"zone.max_length", &p.max_length},
    {"zone.path_step", &p.path_step},
    {"pointcloud.min_height", &p.min_height},
    {"pointcloud.min_cluster_top", &p.min_cluster_top},
    {"pointcloud.max_height", &p.max_height},
    {"pointcloud.cluster_tolerance", &p.cluster_tolerance},
    {"pointcloud.cluster_margin", &p.cluster_margin},
    {"pointcloud.timeout", &p.cloud_timeout},
    {"decision.release_time", &p.release_time},
    {"decision.release_memory_time", &p.release_memory_time},
    {"decision.hold_margin", &p.hold_margin},
    {"decision.min_speed", &p.min_speed},
    {"stop_point.deceleration", &p.stop_decel},
    {"stop_point.margin", &p.stop_margin},
    {"stop_point.min_distance", &p.min_stop_distance},
    {"mpc_path.timeout", &p.path_timeout},
    {"odometry_path.yaw_rate_error_th", &p.yaw_rate_error_th},
    {"odometry_path.lateral_deviation_th", &p.lateral_deviation_th},
    {"odometry_path.fault_duration", &p.fault_duration},
    {"odometry_path.fault_hold_time", &p.fault_hold_time}};
  const std::map<std::string, int *> ints{
    {"pointcloud.min_points", &p.min_points},
    {"decision.on_frames", &p.on_frames},
    {"decision.window_frames", &p.window_frames},
    {"decision.instant_points", &p.instant_points}};
  bool touched = false;
  for (const auto & param : parameters) {
    const auto & name = param.get_name();
    if (name.rfind(ns + ".", 0) != 0) continue;
    const auto key = name.substr(ns.size() + 1);
    if (auto it = doubles.find(key); it != doubles.end()) {
      *it->second = param.as_double();
      touched = true;
    } else if (auto jt = ints.find(key); jt != ints.end()) {
      *jt->second = static_cast<int>(param.as_int());
      touched = true;
    } else if (key == "odometry_path.mode") {
      bool ok = false;
      p.odometry_path_mode = parse_mode(param.as_string(), &ok);
      if (!ok) return false;
      touched = true;
    }
  }
  if (!touched) return true;
  if (!valid(p)) return false;
  out = p;
  return true;
}

std::vector<Pose2D> trajectory_to_base_link(
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & points, size_t seg_idx,
  const geometry_msgs::msg::Pose & ego_pose, double max_length, double * lateral_deviation)
{
  std::vector<Pose2D> out;
  if (points.size() < 2) return out;
  seg_idx = std::min(seg_idx, points.size() - 2);
  const double ex = ego_pose.position.x;
  const double ey = ego_pose.position.y;
  const double eyaw = yaw_of(ego_pose.orientation);
  const double c = std::cos(eyaw);
  const double s = std::sin(eyaw);
  const auto to_base = [&](const geometry_msgs::msg::Pose & p) {
    const double dx = p.position.x - ex;
    const double dy = p.position.y - ey;
    return Pose2D{c * dx + s * dy, -s * dx + c * dy, yaw_of(p.orientation) - eyaw};
  };

  // projection of base_link (origin) on the ego segment
  const auto a = to_base(points[seg_idx].pose);
  const auto b = to_base(points[seg_idx + 1].pose);
  const double vx = b.x - a.x;
  const double vy = b.y - a.y;
  const double len2 = vx * vx + vy * vy;
  double r = len2 > 1e-9 ? std::clamp(-(a.x * vx + a.y * vy) / len2, 0.0, 1.0) : 0.0;
  Pose2D start{a.x + r * vx, a.y + r * vy, a.yaw};
  if (lateral_deviation) {
    // signed: positive when the trajectory is on the left of ego
    // perpendicular distance of ego from the segment line (not the gap to a path that
    // starts ahead of ego)
    *lateral_deviation = len2 > 1e-9 ? (vx * a.y - vy * a.x) / std::sqrt(len2) : std::hypot(a.x, a.y);
  }
  // the path starts ahead of ego (e.g. the MPC prediction starts from its delay compensated
  // state, ~0.5 m ahead at 1.4 m/s): connect it to base_link so the area right in front of
  // the bumper is checked too
  if (r <= 0.0 && start.x > 0.01) out.push_back({0.0, 0.0, 0.0});
  out.push_back(start);
  double travel = 0.0;
  for (size_t i = seg_idx + 1; i < points.size(); ++i) {
    const auto p = to_base(points[i].pose);
    travel += std::hypot(p.x - out.back().x, p.y - out.back().y);
    out.push_back(p);
    if (travel > max_length) break;
  }
  return out;
}

autoware::low_obstacle_filter::Params load_ground_params(rclcpp::Node & node, const std::string & ns)
{
  using autoware_utils_rclcpp::get_or_declare_parameter;
  autoware::low_obstacle_filter::Params g;
  // only the area AEB v2 looks at (zones <= 3 m beyond the bumper, + cluster margin)
  g.crop_x_min = -2.0;
  g.crop_x_max = 7.0;
  g.crop_y_min = -4.0;
  g.crop_y_max = 4.0;
  g.ground_cell_size = get_or_declare_parameter<double>(node, ns + ".ground.cell_size");
  g.ground_percentile = get_or_declare_parameter<double>(node, ns + ".ground.percentile");
  g.ground_min_points_per_cell = static_cast<int>(
    get_or_declare_parameter<int64_t>(node, ns + ".ground.min_points_per_cell"));
  g.ground_max_step = get_or_declare_parameter<double>(node, ns + ".ground.max_step");
  g.ground_slope_correction =
    get_or_declare_parameter<double>(node, ns + ".ground.slope_correction");
  g.ground_fallback_z = 0.0;
  return g;
}

void to_height_above_ground(
  std::vector<Point3> & obstacles, const std::vector<Point3> & ground_source,
  autoware::low_obstacle_filter::LowObstacleFilter & ground)
{
  std::vector<autoware::low_obstacle_filter::Point3> src;
  src.reserve(ground_source.size());
  for (const auto & p : ground_source) src.push_back({p.x, p.y, p.z});
  ground.update_ground(src);
  for (auto & p : obstacles) p.z -= ground.ground_height(p.x, p.y);
}

std::vector<Point3> cloud_to_points(const sensor_msgs::msg::PointCloud2 & msg)
{
  std::vector<Point3> out;
  if (msg.width * msg.height == 0) return out;
  bool has_xyz[3] = {false, false, false};
  for (const auto & f : msg.fields) {
    if (f.name == "x") has_xyz[0] = true;
    if (f.name == "y") has_xyz[1] = true;
    if (f.name == "z") has_xyz[2] = true;
  }
  if (!has_xyz[0] || !has_xyz[1] || !has_xyz[2]) return out;
  out.reserve(msg.width * msg.height);
  sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iy(msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iz(msg, "z");
  for (; ix != ix.end(); ++ix, ++iy, ++iz) {
    if (std::isfinite(*ix) && std::isfinite(*iy) && std::isfinite(*iz)) {
      out.push_back({*ix, *iy, *iz});
    }
  }
  return out;
}

visualization_msgs::msg::MarkerArray make_markers(
  const Result & result, const Params & p, const std::string & frame,
  const geometry_msgs::msg::Pose & origin, const rclcpp::Time & stamp)
{
  using visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray arr;
  const double ox = origin.position.x;
  const double oy = origin.position.y;
  const double oz = origin.position.z;
  const double oyaw = yaw_of(origin.orientation);
  const double c = std::cos(oyaw);
  const double s = std::sin(oyaw);
  const auto to_frame = [&](double x, double y, double z) {
    geometry_msgs::msg::Point q;
    q.x = ox + c * x - s * y;
    q.y = oy + s * x + c * y;
    q.z = oz + z;
    return q;
  };

  int id = 0;
  // color per path: mpc blue, planning green, odometry orange; red when it has a hit
  const double colors[3][3] = {{0.2, 0.5, 1.0}, {0.1, 0.9, 0.2}, {1.0, 0.6, 0.0}};
  for (size_t k = 0; k < result.checks.size() && k < 3; ++k) {
    const auto & chk = result.checks[k];
    Marker m;
    m.header.frame_id = frame;
    m.header.stamp = stamp;
    m.ns = "aeb_v2/" + chk.name;
    m.id = id++;
    m.type = Marker::LINE_STRIP;
    m.action = chk.used ? Marker::ADD : Marker::DELETE;
    m.pose.orientation.w = 1.0;
    const bool hit = chk.hits >= p.min_points;
    m.scale.x = hit ? 0.06 : 0.03;
    m.color.r = hit ? 1.0F : static_cast<float>(colors[k][0]);
    m.color.g = hit ? 0.0F : static_cast<float>(colors[k][1]);
    m.color.b = hit ? 0.0F : static_cast<float>(colors[k][2]);
    m.color.a = 0.9F;
    for (const auto & q : chk.polygon) m.points.push_back(to_frame(q.x, q.y, 0.05 + 0.02 * k));
    if (!chk.polygon.empty()) m.points.push_back(m.points.front());
    arr.markers.push_back(m);
  }
  Marker hit;
  hit.header.frame_id = frame;
  hit.header.stamp = stamp;
  hit.ns = "aeb_v2/stop_obstacle";
  hit.id = id++;
  hit.type = Marker::SPHERE;
  hit.action = (result.stop && result.stop_obstacle) ? Marker::ADD : Marker::DELETE;
  hit.pose.orientation.w = 1.0;
  if (result.stop_obstacle) {
    hit.pose.position = to_frame(result.stop_obstacle->x, result.stop_obstacle->y, 0.3);
  }
  hit.scale.x = hit.scale.y = hit.scale.z = 0.25;
  hit.color.r = 1.0F;
  hit.color.a = 0.9F;
  arr.markers.push_back(hit);
  return arr;
}

std::string summary(const Result & r)
{
  char buf[256];
  int hits[3] = {-1, -1, -1};
  for (size_t k = 0; k < r.checks.size() && k < 3; ++k) {
    if (r.checks[k].used) hits[k] = r.checks[k].hits;
  }
  std::snprintf(
    buf, sizeof(buf),
    "stop=%d zone=%.2f checked=%.2f fault_gate=%d cloud_fresh=%d hits(mpc,planning,odometry)=%d,%d,%d "
    "stop_dist=%.2f %s",
    r.stop ? 1 : 0, r.zone_length, r.checked_length, r.fault_gate ? 1 : 0, r.cloud_fresh ? 1 : 0, hits[0], hits[1],
    hits[2], r.stop_distance.value_or(-1.0), r.reason.c_str());
  return buf;
}

}  // namespace autoware::motion_velocity_planner::aeb_v2
