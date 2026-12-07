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

#include "autoware/motion_velocity_aeb_v2_stop_module/aeb_v2_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::motion_velocity_planner::aeb_v2
{

double zone_length(const Params & p, double velocity)
{
  const double v = std::max(0.0, velocity);
  const double l = v * p.t_latency + v * v / (2.0 * std::max(p.a_brake, 0.1)) + p.length_margin;
  return std::clamp(l, p.min_length, std::max(p.min_length, p.max_length));
}

std::vector<Pose2D> resample_path(const std::vector<Pose2D> & in, double length, double step)
{
  step = std::max(step, 0.01);
  std::vector<Pose2D> out;
  if (in.empty()) {
    for (double s = 0.0; s <= length + 1e-9; s += step) out.push_back({s, 0.0, 0.0});
    return out;
  }

  // keep the forward part: drop duplicates, cut at the first direction reversal
  std::vector<Pose2D> pts{in.front()};
  double prev_dx = 0.0;
  double prev_dy = 0.0;
  for (size_t i = 1; i < in.size(); ++i) {
    const double dx = in[i].x - pts.back().x;
    const double dy = in[i].y - pts.back().y;
    const double d = std::hypot(dx, dy);
    if (d < 1e-3) continue;
    if (pts.size() > 1 && dx * prev_dx + dy * prev_dy < 0.0) break;
    prev_dx = dx;
    prev_dy = dy;
    pts.push_back(in[i]);
  }

  // travel direction of every segment (the pose yaw is not trusted: reverse paths use the
  // travel direction, others the body heading)
  std::vector<double> seg_yaw;
  std::vector<double> cum{0.0};
  for (size_t i = 1; i < pts.size(); ++i) {
    seg_yaw.push_back(std::atan2(pts[i].y - pts[i - 1].y, pts[i].x - pts[i - 1].x));
    cum.push_back(cum.back() + std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y));
  }
  const double total = cum.back();

  size_t seg = 0;
  for (double s = 0.0; s <= std::min(total, length) + 1e-9; s += step) {
    if (seg_yaw.empty()) break;
    while (seg + 1 < seg_yaw.size() && cum[seg + 1] < s) ++seg;
    const double seg_len = cum[seg + 1] - cum[seg];
    const double r = seg_len > 0.0 ? std::clamp((s - cum[seg]) / seg_len, 0.0, 1.0) : 0.0;
    out.push_back(
      {pts[seg].x + r * (pts[seg + 1].x - pts[seg].x),
       pts[seg].y + r * (pts[seg + 1].y - pts[seg].y), seg_yaw[seg]});
  }
  if (out.empty()) {
    out.push_back({pts.front().x, pts.front().y, pts.front().yaw});
  }

  // extend straight with the last heading
  const Pose2D last = out.back();
  double s_done = static_cast<double>(out.size() - 1) * step;
  for (double e = step; s_done + step <= length + 1e-9; e += step) {
    out.push_back({last.x + e * std::cos(last.yaw), last.y + e * std::sin(last.yaw), last.yaw});
    s_done += step;
  }
  return out;
}

std::vector<Pose2D> arc_path(
  double velocity, double yaw_rate, double max_curvature, double length, double step)
{
  step = std::max(step, 0.01);
  const double v = std::max(std::abs(velocity), 0.1);
  const double k = std::clamp(yaw_rate / v, -max_curvature, max_curvature);
  std::vector<Pose2D> out;
  for (double s = 0.0; s <= length + 1e-9; s += step) {
    if (std::abs(k) < 1e-6) {
      out.push_back({s, 0.0, 0.0});
    } else {
      out.push_back({std::sin(k * s) / k, (1.0 - std::cos(k * s)) / k, k * s});
    }
  }
  return out;
}

namespace
{
Point2 corner(const Pose2D & p, double fx, double fy)
{
  const double c = std::cos(p.yaw);
  const double s = std::sin(p.yaw);
  return {p.x + c * fx - s * fy, p.y + s * fx + c * fy};
}

bool inside(const Point2 * poly, size_t n, double x, double y)
{
  bool in = false;
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    if (
      ((poly[i].y > y) != (poly[j].y > y)) &&
      (x < (poly[j].x - poly[i].x) * (y - poly[i].y) / (poly[j].y - poly[i].y) + poly[i].x)) {
      in = !in;
    }
  }
  return in;
}
}  // namespace

std::vector<Point2> swept_polygon(
  const std::vector<Pose2D> & path, double front_offset, double half_width)
{
  std::vector<Point2> poly;
  for (const auto & p : path) poly.push_back(corner(p, front_offset, half_width));
  for (auto it = path.rbegin(); it != path.rend(); ++it) {
    poly.push_back(corner(*it, front_offset, -half_width));
  }
  return poly;
}

void check_path(PathCheck & check, const std::vector<Point3> & cloud, const Params & p)
{
  check.hits = 0;
  check.first_hit_travel.reset();
  check.first_hit_point.reset();
  const auto & path = check.path;
  if (path.size() < 2) return;

  const double hw = p.half_width + p.lateral_margin;
  std::vector<Point2> left;
  std::vector<Point2> right;
  double min_x = std::numeric_limits<double>::max();
  double min_y = min_x;
  double max_x = -min_x;
  double max_y = -min_x;
  for (const auto & pose : path) {
    left.push_back(corner(pose, p.front_offset, hw));
    right.push_back(corner(pose, p.front_offset, -hw));
    for (const auto & c : {left.back(), right.back()}) {
      min_x = std::min(min_x, c.x);
      max_x = std::max(max_x, c.x);
      min_y = std::min(min_y, c.y);
      max_y = std::max(max_y, c.y);
    }
  }

  double best = std::numeric_limits<double>::max();
  for (const auto & pt : cloud) {
    if (pt.x < min_x || pt.x > max_x || pt.y < min_y || pt.y > max_y) continue;
    for (size_t k = 0; k + 1 < path.size(); ++k) {
      const Point2 quad[4] = {left[k], left[k + 1], right[k + 1], right[k]};
      const double qx0 = std::min({quad[0].x, quad[1].x, quad[2].x, quad[3].x});
      const double qx1 = std::max({quad[0].x, quad[1].x, quad[2].x, quad[3].x});
      if (pt.x < qx0 || pt.x > qx1) continue;
      const double qy0 = std::min({quad[0].y, quad[1].y, quad[2].y, quad[3].y});
      const double qy1 = std::max({quad[0].y, quad[1].y, quad[2].y, quad[3].y});
      if (pt.y < qy0 || pt.y > qy1) continue;
      if (inside(quad, 4, pt.x, pt.y)) {
        ++check.hits;
        const double travel = static_cast<double>(k) * p.path_step;
        if (travel < best) {
          best = travel;
          check.first_hit_point = Point2{pt.x, pt.y};
        }
        break;
      }
    }
  }
  if (check.hits > 0) check.first_hit_travel = best;
}

std::vector<Point3> filter_obstacles(
  const std::vector<Point3> & cloud, const Params & p, double min_x, double max_x, double min_y,
  double max_y)
{
  std::vector<Point3> cand;
  for (const auto & pt : cloud) {
    if (pt.z < p.min_height || pt.z > p.max_height) continue;
    if (pt.x < min_x || pt.x > max_x || pt.y < min_y || pt.y > max_y) continue;
    cand.push_back(pt);
  }
  if (cand.empty()) return cand;

  // Cluster on a fine occupancy grid, not on points: the cost then depends on the number of
  // occupied cells (bounded by the area around the zones), not on the point density (a wall or
  // a person right next to the lidar gives thousands of points in a few cells). Two cells join
  // when their centres are within cluster_tolerance; the top of a cluster is its highest point.
  constexpr double cell = 0.1;
  const double tol = std::max(p.cluster_tolerance, cell);
  const int reach = static_cast<int>(std::floor(tol / cell + 1e-9));
  const auto key = [](int ix, int iy) {
    return (static_cast<int64_t>(ix) << 32) ^ static_cast<int64_t>(static_cast<uint32_t>(iy));
  };
  std::unordered_map<int64_t, size_t> cell_index;
  cell_index.reserve(cand.size());
  std::vector<std::pair<int, int>> cells;
  std::vector<float> cell_top;
  std::vector<size_t> point_cell(cand.size());
  for (size_t i = 0; i < cand.size(); ++i) {
    const int ix = static_cast<int>(std::floor(cand[i].x / cell));
    const int iy = static_cast<int>(std::floor(cand[i].y / cell));
    const auto [it, added] = cell_index.try_emplace(key(ix, iy), cells.size());
    if (added) {
      cells.emplace_back(ix, iy);
      cell_top.push_back(cand[i].z);
    } else {
      cell_top[it->second] = std::max(cell_top[it->second], cand[i].z);
    }
    point_cell[i] = it->second;
  }
  std::vector<size_t> parent(cells.size());
  std::iota(parent.begin(), parent.end(), 0);
  const auto find = [&](size_t a) {
    while (parent[a] != a) a = parent[a] = parent[parent[a]];
    return a;
  };
  const double reach2 = (tol / cell) * (tol / cell) + 1e-9;
  for (size_t c = 0; c < cells.size(); ++c) {
    for (int dx = 0; dx <= reach; ++dx) {
      for (int dy = -reach; dy <= reach; ++dy) {
        if (dx == 0 && dy <= 0) continue;  // every pair once
        if (static_cast<double>(dx * dx + dy * dy) > reach2) continue;
        const auto it = cell_index.find(key(cells[c].first + dx, cells[c].second + dy));
        if (it == cell_index.end()) continue;
        const size_t a = find(c);
        const size_t b = find(it->second);
        if (a != b) parent[a] = b;
      }
    }
  }
  std::vector<float> top(cells.size(), -1e9F);
  for (size_t c = 0; c < cells.size(); ++c) {
    auto & t = top[find(c)];
    t = std::max(t, cell_top[c]);
  }
  std::vector<Point3> out;
  out.reserve(cand.size());
  for (size_t i = 0; i < cand.size(); ++i) {
    if (top[find(point_cell[i])] >= static_cast<float>(p.min_cluster_top)) out.push_back(cand[i]);
  }
  return out;
}

void AebV2Checker::reset()
{
  last_cloud_stamp_ = -1.0;
  recent_hits_.clear();
  stopping_ = false;
  latched_length_ = 0.0;
  memory_length_ = 0.0;
  memory_until_ = -1.0;
  memory_last_now_ = -1.0;
  last_hit_time_ = -1.0;
  fault_since_.reset();
  fault_until_ = -1.0;
  last_obstacle_.reset();
}

bool AebV2Checker::update_fault_gate(const Inputs & in)
{
  const auto & p = params_;
  bool error = false;
  if (in.velocity > p.min_speed && in.measured_yaw_rate && in.expected_yaw_rate) {
    error |= std::abs(*in.measured_yaw_rate - *in.expected_yaw_rate) > p.yaw_rate_error_th;
  }
  if (in.lateral_deviation) {
    error |= std::abs(*in.lateral_deviation) > p.lateral_deviation_th;
  }
  if (error) {
    if (!fault_since_) fault_since_ = in.now;
    if (in.now - *fault_since_ >= p.fault_duration) fault_until_ = in.now + p.fault_hold_time;
  } else {
    fault_since_.reset();
  }
  return in.now <= fault_until_;
}

Result AebV2Checker::update(const Inputs & in)
{
  const auto & p = params_;
  Result r;
  const double v = in.velocity > p.min_speed ? in.velocity : 0.0;
  r.zone_length = zone_length(p, v);
  // while stopping keep at least the zone that triggered, so a slowing robot does not release
  // the obstacle it is braking for (stop / go oscillation)
  // after a release keep the rest of the latched zone (it moves with the world: shortened by
  // the distance driven) for release_memory_time
  if (!stopping_ && memory_length_ > 0.0) {
    const double dt = std::clamp(in.now - memory_last_now_, 0.0, 0.5);
    memory_length_ -= v * dt;
    memory_last_now_ = in.now;
    if (in.now > memory_until_ || memory_length_ <= r.zone_length) memory_length_ = 0.0;
  }
  const double length = stopping_ ? std::max(r.zone_length, latched_length_)
                                  : std::max(r.zone_length, memory_length_);
  r.checked_length = length;
  r.fault_gate = update_fault_gate(in);

  const bool use_odom = p.odometry_path_mode == OdometryPathMode::ALWAYS ||
                        (p.odometry_path_mode == OdometryPathMode::GATED && r.fault_gate);

  // paths
  PathCheck mpc;
  PathCheck planning;
  PathCheck odom;
  mpc.name = "mpc";
  planning.name = "planning";
  odom.name = "odometry";
  if (in.mpc_path && !in.mpc_path->empty()) {
    mpc.used = true;
    mpc.path = resample_path(*in.mpc_path, length, p.path_step);
  }
  if (!in.planning_path.empty()) {
    planning.used = true;
    planning.path = resample_path(in.planning_path, length, p.path_step);
  }
  if (use_odom) {
    odom.used = true;
    odom.path = arc_path(
      v, in.measured_yaw_rate.value_or(0.0), p.max_curvature, length, p.path_step);
  }

  r.cloud_fresh = in.cloud != nullptr && in.cloud_stamp >= 0.0 &&
                  in.now - in.cloud_stamp <= p.cloud_timeout;
  r.new_cloud = r.cloud_fresh && in.cloud_stamp != last_cloud_stamp_;

  // obstacle points near the zones (with margin, so a cluster reaching out of a zone, e.g.
  // the torso of a person whose legs are in the zone, still gives its height)
  double bx0 = std::numeric_limits<double>::max();
  double by0 = bx0;
  double bx1 = -bx0;
  double by1 = -bx0;
  for (auto * c : {&mpc, &planning, &odom}) {
    if (!c->used) continue;
    c->polygon = swept_polygon(c->path, p.front_offset, p.half_width + p.lateral_margin);
    for (const auto & q : c->polygon) {
      bx0 = std::min(bx0, q.x);
      bx1 = std::max(bx1, q.x);
      by0 = std::min(by0, q.y);
      by1 = std::max(by1, q.y);
    }
  }
  std::vector<Point3> obstacles;
  if (r.cloud_fresh && bx1 >= bx0) {
    const double m = p.cluster_margin;
    obstacles = filter_obstacles(*in.cloud, p, bx0 - m, bx1 + m, by0 - m, by1 + m);
  }
  r.valid_points = static_cast<int>(obstacles.size());

  std::optional<double> first_travel;
  std::optional<Point2> first_point;
  int max_hits = 0;
  for (auto * c : {&mpc, &planning, &odom}) {
    if (!c->used) continue;
    if (r.cloud_fresh) check_path(*c, obstacles, p);
    max_hits = std::max(max_hits, c->hits);
    if (c->hits >= p.min_points) {
      r.hit_this_frame = true;
      if (!first_travel || *c->first_hit_travel < *first_travel) {
        first_travel = c->first_hit_travel;
        first_point = c->first_hit_point;
      }
    }
  }
  r.checks = {mpc, planning, odom};

  bool trigger = false;
  if (r.new_cloud) {
    last_cloud_stamp_ = in.cloud_stamp;
    recent_hits_.push_back(r.hit_this_frame ? 1 : 0);
    while (static_cast<int>(recent_hits_.size()) > std::max(1, p.window_frames)) {
      recent_hits_.erase(recent_hits_.begin());
    }
    if (r.hit_this_frame) {
      last_hit_time_ = in.now;
      last_obstacle_ = first_point;
    }
    const int n = std::accumulate(recent_hits_.begin(), recent_hits_.end(), 0);
    if (r.hit_this_frame && (n >= p.on_frames || max_hits >= p.instant_points)) {
      trigger = true;
      r.reason = n >= p.on_frames
                   ? "hit on " + std::to_string(n) + " of " + std::to_string(recent_hits_.size()) + " frames"
                   : "hit with " + std::to_string(max_hits) + " points";
    }
  }

  if (!stopping_ && trigger) {
    stopping_ = true;
    latched_length_ = length;
  } else if (
    stopping_ && r.cloud_fresh && !r.hit_this_frame && in.now - last_hit_time_ >= p.release_time) {
    stopping_ = false;
    if (p.release_memory_time > 0.0) {
      memory_length_ = latched_length_;
      memory_until_ = in.now + p.release_memory_time;
      memory_last_now_ = in.now;
    }
    latched_length_ = 0.0;
    recent_hits_.clear();
    r.reason = "clear";
  }

  if (stopping_ && r.hit_this_frame && first_travel) {
    latched_length_ =
      std::max(latched_length_, std::min(*first_travel + p.hold_margin, p.max_length));
  }

  r.stop = stopping_;
  if (stopping_) {
    double d = v * v / (2.0 * std::max(p.stop_decel, 0.1));
    if (first_travel) d = std::min(d, *first_travel - p.stop_margin);
    r.stop_distance = std::max(d, p.min_stop_distance);
    r.stop_obstacle = last_obstacle_;
  }
  return r;
}

}  // namespace autoware::motion_velocity_planner::aeb_v2
