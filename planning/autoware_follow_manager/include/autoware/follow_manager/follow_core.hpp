// Copyright 2026 azzamwildan462
// SPDX-License-Identifier: Apache-2.0

#ifndef AUTOWARE__FOLLOW_MANAGER__FOLLOW_CORE_HPP_
#define AUTOWARE__FOLLOW_MANAGER__FOLLOW_CORE_HPP_

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace autoware::follow_manager
{
struct Point
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct PathPose
{
  Point position;
  double yaw{0.0};
};

/// The driven path of a lanelet, or of several in a row: the bounds blended by prefer_lateral_ratio.
class LanePath
{
public:
  /// ratio: -1 left bound, 0 centre, +1 right bound. Throws std::invalid_argument on bad geometry.
  LanePath(const std::vector<Point> & left, const std::vector<Point> & right, double ratio);
  /// The next lanelet; it begins where this one ends. Throws std::invalid_argument if it does not.
  void append(const LanePath & next);
  double length() const { return s_.back(); }
  PathPose at(double s) const;
  /// {s, lateral offset (left positive)}; s runs past both ends along the first / last segment.
  /// near: where it was before. Another part of a bent path must be clearly closer to win. A path may
  /// lie over itself (laps around a pillar): of equally close laps the one nearest to near is taken.
  std::pair<double, double> project(
    double x, double y, std::optional<double> near = std::nullopt) const;
  /// how far a point beside the path is inside the lanelet; negative: outside its left/right bound
  double inside(double s, double lateral) const;

private:
  std::vector<Point> p_;
  std::vector<double> s_, left_, right_;  // left_, right_: path to bound [m]
};

struct Params
{
  double start_gap{0.7};     // a new route, first or other direction: the drone is this far away [m] ...
  double start_time{1.0};    // ... for this long without a break [s]
  double stop_gap{0.12};     // driving: stand when a hovering drone is this close [m]
  double restart_gap{0.35};  // standing under it, same direction: drive on beyond this [m]
  double trail{0.15};        // stay this far behind a moving drone [m]
  double kp{0.7};
  double v_max{1.0};
  double v_min{0.12};
  double accel{0.6};
  double goal_margin{1.3};  // goal (base_link) to lanelet end; must exceed the front overhang
  double end_margin{3.5};   // base_link is never sent closer than this to a lanelet end [m]
  double arrival_distance{2.0};  // arrival_check_longitudinal_* of the mission planner [m]
  double drone_timeout{1.0};
  double odom_timeout{0.5};
  double watchdog_timeout{1.0};
  double drone_filter{0.5};       // time constant of the position and speed filter of the drone [s]
  double drone_max_speed{3.0};    // faster changes of position are treated as jumps [m/s]
  double drone_max_lateral{4.0};  // [m]
  double ego_max_outside{1.0};    // base_link this far outside the lanelet bounds [m]
  double ego_max_yaw{1.5};        // [rad]
  double route_timeout{3.0};
  double retry_interval{1.0};
  void validate() const;  // throws std::invalid_argument
};

enum class State : uint8_t { IDLE = 0, HOLD, ROUTING, MOVE, STOPPING };

struct RouteRequest
{
  uint64_t generation{0};
  int direction{1};
  double goal_s{0.0};
};

struct Output
{
  std::optional<double> velocity_limit;  // nullopt: no limit from us
  std::optional<RouteRequest> route;
};

/// The follow logic without ROS. Time is passed in [s], from a monotonic clock.
/// The goal stays at the end of the lanelet; the velocity limit keeps the link under the drone.
/// Any input that is missing, old or impossible gives limit 0.
class FollowCore
{
public:
  explicit FollowCore(const Params & params) : c_(params) { c_.validate(); }

  /// All inspection lanelets (a row of connected ones counts as one). The one the robot stands on is chosen when follow is enabled, and
  /// kept until it is disabled. why: reported while there is no usable lanelet.
  void set_lanes(const std::map<int64_t, LanePath> & lanes, const std::string & why);
  const LanePath * lane() const { return lane_ ? &*lane_ : nullptr; }
  int64_t lane_id() const { return lane_id_; }  // 0: none chosen
  void set_link(double x, double y);  // aligned link in base_link
  void set_enabled(bool on, double t);
  /// AUTONOMOUS and under Autoware control. Never requested from here: a STOP by the operator stays.
  void set_auto_mode(bool on) { auto_mode_ = on; }
  void set_watchdog(double t) { t_watchdog_ = t; }
  /// The lanelet the current route leads to: chosen first when lanelets lie over each other.
  void set_route_lane(int64_t id) { route_lane_ = id; }
  void set_route_state(int state) { route_state_ = state; }
  /// ours: made by a follow manager (also an earlier process); current: the one we asked for last
  void set_route(bool ours, bool current);
  bool set_odometry(double t, double x, double y, double yaw, double v);
  bool set_drone(double t, double x, double y);
  void set_route_result(uint64_t generation, bool success, double t);
  Output step(double t);

  State state() const { return state_; }
  int direction() const { return dir_; }
  const std::string & reason() const { return why_; }
  std::optional<bool> enabled() const { return enabled_; }
  bool has_link() const { return link_.has_value(); }
  uint64_t generation() const { return generation_; }
  std::optional<double> ego_s() const { return ego_ ? std::optional(ego_->s) : std::nullopt; }
  std::optional<double> link_s() const { return ego_ ? std::optional(ego_->link_s) : std::nullopt; }
  std::optional<double> drone_s() const { return drone_ ? std::optional(drone_->s) : std::nullopt; }
  double drone_speed() const { return drone_v_; }

private:
  struct Ego
  {
    double t, s, lateral, yaw_error, link_s;
  };
  struct Drone
  {
    double t, s, lateral;
  };
  struct Jump
  {
    double s, lateral;
    int count;
  };
  void go(State s, double t);
  void leave_lane();
  void choose_lane(double x, double y);
  void route_failed(double t);
  std::string problem(double t) const;
  double target() const;  // base_link position that puts the link under the drone, kept in the lane

  Params c_;
  std::map<int64_t, LanePath> lanes_;
  std::optional<LanePath> lane_;
  int64_t lane_id_{0}, route_lane_{0};
  std::string lane_problem_{"no map"};
  std::optional<Point> link_;
  std::optional<bool> enabled_;
  std::optional<Ego> ego_;
  std::optional<Drone> drone_;
  std::optional<Jump> jump_;
  std::optional<double> t_watchdog_, t_moving_, t_odom_, t_last_, t_far_;
  double drone_v_{0.0}, limit_{0.0}, t_state_{0.0}, t_retry_{0.0};
  State state_{State::IDLE};
  int dir_{1}, route_state_{0}, failures_{0}, far_{0};  // far_: side of the drone beyond start_gap
  uint64_t generation_{0};
  bool auto_mode_{false}, route_ours_{false}, foreign_{false}, at_drone_{true};
  std::string why_;
};
}  // namespace autoware::follow_manager
#endif  // AUTOWARE__FOLLOW_MANAGER__FOLLOW_CORE_HPP_
