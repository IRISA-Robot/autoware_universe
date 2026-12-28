// Copyright 2026 azzamwildan462
// SPDX-License-Identifier: Apache-2.0

#include "autoware/follow_manager/follow_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace autoware::follow_manager
{
namespace
{
constexpr int ROUTE_UNSET = 2;  // autoware_planning_msgs/RouteState
constexpr int ROUTE_SET = 4;

double distance(const Point & a, const Point & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

std::vector<double> arc_lengths(const std::vector<Point> & p)
{
  std::vector<double> s{0.0};
  for (size_t i = 1; i < p.size(); ++i) s.push_back(s.back() + distance(p[i - 1], p[i]));
  return s;
}

Point interpolate(const std::vector<Point> & p, const std::vector<double> & s, const double at)
{
  size_t i = 0;
  while (i + 2 < p.size() && at > s[i + 1]) ++i;
  const double l = s[i + 1] - s[i];
  const double r = l > 1e-9 ? (at - s[i]) / l : 0.0;
  return {
    p[i].x + r * (p[i + 1].x - p[i].x), p[i].y + r * (p[i + 1].y - p[i].y),
    p[i].z + r * (p[i + 1].z - p[i].z)};
}
}  // namespace

LanePath::LanePath(
  const std::vector<Point> & left, const std::vector<Point> & right, const double ratio)
{
  if (left.size() < 2 || right.size() < 2) throw std::invalid_argument("lanelet bound too short");
  if (!std::isfinite(ratio) || std::abs(ratio) > 1.0) throw std::invalid_argument("bad ratio");
  for (const auto * bound : {&left, &right}) {
    for (const auto & q : *bound) {
      if (!std::isfinite(q.x) || !std::isfinite(q.y)) throw std::invalid_argument("bound not finite");
    }
  }
  const auto sl = arc_lengths(left);
  const auto sr = arc_lengths(right);
  const double longest = std::max(sl.back(), sr.back());
  if (longest < 1.0 || longest > 1e5) throw std::invalid_argument("bad lanelet length");
  const int n = std::max(1, static_cast<int>(std::ceil(longest / 0.5)));
  const double k = (1.0 + ratio) / 2.0;
  for (int i = 0; i <= n; ++i) {
    const double f = static_cast<double>(i) / n;
    const auto a = interpolate(left, sl, f * sl.back());
    const auto b = interpolate(right, sr, f * sr.back());
    const Point q{a.x + k * (b.x - a.x), a.y + k * (b.y - a.y), a.z + k * (b.z - a.z)};
    if (p_.empty() || distance(p_.back(), q) > 1e-3) {
      p_.push_back(q);
      left_.push_back(distance(a, q));
      right_.push_back(distance(b, q));
    }
  }
  if (p_.size() < 2) throw std::invalid_argument("degenerate lanelet");
  s_ = arc_lengths(p_);
}

void LanePath::append(const LanePath & next)
{
  if (distance(p_.back(), next.p_.front()) > 0.1) {
    throw std::invalid_argument("lanelets do not join");
  }
  p_.insert(p_.end(), next.p_.begin() + 1, next.p_.end());
  left_.insert(left_.end(), next.left_.begin() + 1, next.left_.end());
  right_.insert(right_.end(), next.right_.begin() + 1, next.right_.end());
  s_ = arc_lengths(p_);
}

PathPose LanePath::at(const double s) const
{
  size_t i = 0;
  while (i + 2 < p_.size() && s > s_[i + 1]) ++i;
  return {interpolate(p_, s_, s), std::atan2(p_[i + 1].y - p_[i].y, p_[i + 1].x - p_[i].x)};
}

std::pair<double, double> LanePath::project(
  const double x, const double y, const std::optional<double> near) const
{
  double best = -1.0;
  std::pair<double, double> out{0.0, 0.0};
  const size_t last = p_.size() - 2;
  for (size_t i = 0; i <= last; ++i) {
    const auto & a = p_[i];
    const double l = s_[i + 1] - s_[i];
    const double dx = (p_[i + 1].x - a.x) / l;
    const double dy = (p_[i + 1].y - a.y) / l;
    double q = (x - a.x) * dx + (y - a.y) * dy;
    if (i > 0) q = std::max(q, 0.0);
    if (i < last) q = std::min(q, l);
    double d = std::hypot(x - a.x - q * dx, y - a.y - q * dy);
    if (near) {
      const double away = std::abs(s_[i] + q - *near);
      if (away > 2.0) d += 1.0 + 0.001 * away;
    }
    if (best < 0.0 || d < best) {
      best = d;
      out = {s_[i] + q, dx * (y - a.y) - dy * (x - a.x)};
    }
  }
  return out;
}

double LanePath::inside(const double s, const double lateral) const
{
  size_t i = 0;
  while (i + 2 < p_.size() && s > s_[i + 1]) ++i;
  const double r = std::clamp((s - s_[i]) / (s_[i + 1] - s_[i]), 0.0, 1.0);
  const double left = left_[i] + r * (left_[i + 1] - left_[i]);
  const double right = right_[i] + r * (right_[i + 1] - right_[i]);
  return std::min(left - lateral, right + lateral);
}

void Params::validate() const
{
  const auto need = [](const bool ok, const char * what) {
    if (!ok) throw std::invalid_argument(std::string("follow_manager parameter: ") + what);
  };
  for (const double v :
       {start_gap, start_time, stop_gap, restart_gap, kp, v_max, v_min, accel, goal_margin, end_margin,
        arrival_distance, drone_timeout, odom_timeout, watchdog_timeout, drone_filter, drone_max_speed, drone_max_lateral,
        ego_max_outside, ego_max_yaw, route_timeout, retry_interval}) {
    need(std::isfinite(v) && v > 0.0, "every value must be positive");
  }
  need(std::isfinite(trail) && trail >= 0.0, "trail >= 0");
  need(stop_gap < restart_gap && restart_gap <= start_gap, "stop_gap < restart_gap <= start_gap");
  need(v_min < v_max, "v_min < v_max");
  // Standing within arrival_distance of the goal counts as arrived, and on arrival Autoware leaves
  // AUTONOMOUS: the robot must never stand that close while it follows.
  need(
    end_margin >= goal_margin + arrival_distance + 0.1,
    "end_margin >= goal_margin + arrival_distance + 0.1");
}

void FollowCore::set_lanes(const std::map<int64_t, LanePath> & lanes, const std::string & why)
{
  leave_lane();
  lanes_.clear();
  lane_problem_ = why;
  for (const auto & [id, lane] : lanes) {
    if (lane.length() >= 2.0 * c_.end_margin + 1.0) {
      lanes_.emplace(id, lane);
    } else {
      lane_problem_ = "inspection lanelet too short";
    }
  }
}

void FollowCore::leave_lane()
{
  lane_.reset();
  lane_id_ = 0;
  ego_.reset();
  drone_.reset();
  jump_.reset();
}

void FollowCore::choose_lane(const double x, const double y)
{
  double best = -c_.ego_max_outside;
  for (const auto & [id, lane] : lanes_) {
    const auto [s, lateral] = lane.project(x, y, 0.5 * lane.length());
    const double in = std::min({lane.inside(s, lateral), s, lane.length() - s});
    if (in < -c_.ego_max_outside || (id != route_lane_ && in < best)) continue;
    best = id == route_lane_ ? std::numeric_limits<double>::max() : in;
    lane_ = lane;
    lane_id_ = id;
  }
}

void FollowCore::set_link(const double x, const double y)
{
  if (std::isfinite(x) && std::isfinite(y)) link_ = Point{x, y, 0.0};
}

void FollowCore::set_enabled(const bool on, const double t)
{
  if (enabled_ && *enabled_ == on) return;
  enabled_ = on;
  ++generation_;
  limit_ = 0.0;
  far_ = 0;
  leave_lane();
  go(on ? State::HOLD : State::IDLE, t);
}

void FollowCore::set_route(const bool ours, const bool current)
{
  route_ours_ = ours;
  foreign_ = !current;
}

bool FollowCore::set_odometry(
  const double t, const double x, const double y, const double yaw, const double v)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) || !std::isfinite(v)) {
    return false;
  }
  // Standing still must have been seen without a gap: silence is not standstill.
  if (std::abs(v) > 0.02 || !t_moving_ || !t_odom_ || t - *t_odom_ > 0.25) t_moving_ = t;
  t_odom_ = t;
  if (!lane_ && enabled_ && *enabled_) choose_lane(x, y);
  if (!lane_ || !link_) return true;
  // Laps lie over each other: without a history take one in the middle, there is room both ways.
  const auto [s, lateral] = lane_->project(x, y, ego_ ? ego_->s : 0.5 * lane_->length());
  const double c = std::cos(yaw);
  const double n = std::sin(yaw);
  const double link_s =
    lane_->project(x + c * link_->x - n * link_->y, y + n * link_->x + c * link_->y, s).first;
  const double e = yaw - lane_->at(s).yaw;
  ego_ = Ego{t, s, lateral, std::atan2(std::sin(e), std::cos(e)), link_s};
  return true;
}

bool FollowCore::set_drone(const double t, const double x, const double y)
{
  if (!std::isfinite(x) || !std::isfinite(y)) return false;
  if (!lane_) return true;
  // Around a pillar both ends of the lanelet are close to the drone: stay with the same one.
  const bool recent = drone_ && t - drone_->t < 5.0;
  std::optional<double> near;
  if (recent) {
    near = drone_->s;
  } else if (ego_) {
    near = ego_->link_s;  // the lap the robot is on
  }
  auto [s, lateral] = lane_->project(x, y, near);
  if (recent) {
    const double dt = std::max(t - drone_->t, 0.02);
    const double ds = s - drone_->s;
    const double dl = lateral - drone_->lateral;
    if (std::hypot(ds, dl) > 0.5 + c_.drone_max_speed * dt) {
      // a jump is believed only when 5 samples in a row agree on the new place
      const bool same = jump_ && std::hypot(s - jump_->s, lateral - jump_->lateral) < 0.5;
      jump_ = Jump{s, lateral, same ? jump_->count + 1 : 1};
      if (jump_->count < 5) return false;
      drone_v_ = 0.0;
    } else {
      // Fading-memory filter of position and speed: smooths noise, no lag at constant speed.
      const double keep = std::exp(-dt / c_.drone_filter);
      const double error = ds - drone_v_ * dt;
      const double gain = 1.0 - keep * keep;
      s = drone_->s + drone_v_ * dt + gain * error;
      lateral = drone_->lateral + gain * dl;
      drone_v_ = std::clamp(drone_v_ + (1.0 - keep) * (1.0 - keep) / dt * error, -1.0, 1.0);
    }
  } else {
    drone_v_ = 0.0;
  }
  jump_.reset();
  drone_ = Drone{t, s, lateral};
  return true;
}

void FollowCore::set_route_result(const uint64_t generation, const bool success, const double t)
{
  if (generation != generation_ || state_ != State::ROUTING) return;  // a late answer
  if (!success) {
    route_failed(t);
    return;
  }
  failures_ = 0;
  at_drone_ = false;
  go(State::MOVE, t);
}

void FollowCore::go(const State s, const double t)
{
  state_ = s;
  t_state_ = t;
}

void FollowCore::route_failed(const double t)
{
  ++generation_;
  ++failures_;
  t_retry_ = t + std::min(5.0, c_.retry_interval * failures_);
  go(State::HOLD, t);
}

std::string FollowCore::problem(const double t) const
{
  if (lanes_.empty()) return lane_problem_;
  if (!t_odom_ || t - *t_odom_ > c_.odom_timeout) return "no odometry";
  if (!lane_) return "robot not on an inspection lanelet";
  if (!link_) return "no transform to the aligned link";
  if (!ego_ || t - ego_->t > c_.odom_timeout) return "no odometry";
  if (!auto_mode_) return "not in AUTONOMOUS mode";
  if (!t_watchdog_ || t - *t_watchdog_ > c_.watchdog_timeout) return "no watchdog";
  if (!drone_ || t - drone_->t > c_.drone_timeout) return "no drone pose";
  if (
    lane_->inside(ego_->s, ego_->lateral) < -c_.ego_max_outside || ego_->s < -0.5 ||
    ego_->s > lane_->length() + 0.5) {
    return "robot not on the inspection lanelet";
  }
  if (std::abs(ego_->yaw_error) > c_.ego_max_yaw) return "robot heading not along the lanelet";
  if (std::abs(drone_->lateral) > c_.drone_max_lateral) return "drone too far beside the lanelet";
  return "";
}

double FollowCore::target() const
{
  return std::clamp(
    drone_->s + (ego_->s - ego_->link_s), c_.end_margin, lane_->length() - c_.end_margin);
}

Output FollowCore::step(const double t)
{
  const double dt = t_last_ ? std::clamp(t - *t_last_, 0.0, 0.5) : 0.1;
  t_last_ = t;
  if (!enabled_ || !*enabled_) {
    limit_ = 0.0;
    why_.clear();
    // Our route still leads to the end of the lanelet: hold until somebody sets another one.
    if (enabled_ && route_ours_) {
      why_ = "waiting for the next route";
      return {0.0, std::nullopt};
    }
    return {};
  }
  why_ = problem(t);
  const bool still = t_moving_ && t - *t_moving_ > 0.3 && t - *t_odom_ < 0.25;
  if (state_ == State::ROUTING && t - t_state_ > c_.route_timeout) route_failed(t);
  if (!why_.empty()) {
    limit_ = 0.0;
    far_ = 0;
    if (state_ == State::STOPPING && still) go(State::HOLD, t);
    return {0.0, std::nullopt};
  }

  Output out;
  double v = 0.0;
  const double goal_base = target();
  const double gap = goal_base - ego_->s;
  // Hysteresis of a new route: noise and hover drift come back within start_gap or start_time.
  const int far = gap > c_.start_gap ? 1 : gap < -c_.start_gap ? -1 : 0;
  if (far != far_) t_far_ = t;
  far_ = far;
  // Twice as far is no noise: around a pillar the drone turns back faster than the robot can follow,
  // do not give it a second more.
  const double wait = std::abs(gap) > 2.0 * c_.start_gap ? std::min(0.3, c_.start_time) : c_.start_time;
  const bool far_long = far != 0 && t - *t_far_ >= wait;
  switch (state_) {
    case State::HOLD:
      if (far_long && still && route_state_ >= ROUTE_UNSET && t >= t_retry_) {
        dir_ = gap > 0.0 ? 1 : -1;
        foreign_ = false;
        go(State::ROUTING, t);
        out.route = RouteRequest{
          ++generation_, dir_, dir_ > 0 ? lane_->length() - c_.goal_margin : c_.goal_margin};
      }
      break;
    case State::STOPPING:
      if (still) go(State::HOLD, t);
      break;
    case State::MOVE: {
      const double ahead = dir_ * gap;
      // at the end of the lane the drone may fly on: stand there, do not go along
      const bool clamped =
        std::abs(goal_base - (drone_->s + ego_->s - ego_->link_s)) > 1e-9;
      const double drone_v = clamped ? 0.0 : dir_ * drone_v_;
      const bool lost = route_state_ < ROUTE_SET && t - t_state_ > 1.0;
      const bool dead = route_state_ != ROUTE_SET && limit_ > 0.2 && t_moving_ &&
                        t - std::max(*t_moving_, t_state_) > 4.0;  // "arrived", but the drone went on
      if (foreign_ || lost || dead || (far_long && far == -dir_)) {
        go(State::STOPPING, t);
        break;
      }
      if (at_drone_) {
        at_drone_ = ahead < c_.restart_gap;
      } else if (ahead < c_.stop_gap && drone_v < 0.1) {
        at_drone_ = true;
      }
      if (!at_drone_ && ahead > -0.3) {
        const double vd = std::max(0.0, drone_v);
        const double trail = c_.trail * std::min(1.0, vd / 0.3);
        const double least = vd < 0.1 || ahead > trail ? c_.v_min : 0.0;
        v = std::clamp(vd + c_.kp * (ahead - trail), least, c_.v_max);
      }
      break;
    }
    default:
      go(State::HOLD, t);
  }
  limit_ = v > 0.0 ? std::min(v, std::max(limit_, 0.25) + c_.accel * dt) : 0.0;
  out.velocity_limit = limit_;
  return out;
}
}  // namespace autoware::follow_manager
