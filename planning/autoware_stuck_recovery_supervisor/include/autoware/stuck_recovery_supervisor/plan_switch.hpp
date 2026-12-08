// Copyright 2026 azzamwildan462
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

#ifndef AUTOWARE__STUCK_RECOVERY_SUPERVISOR__PLAN_SWITCH_HPP_
#define AUTOWARE__STUCK_RECOVERY_SUPERVISOR__PLAN_SWITCH_HPP_

// [PLAN-HOLD 2026-12-08] When the recovery optimizer may replace the plan being driven.
//
// Before: freespace replans every 0.5 s from wherever the robot is, and a new plan was adopted
// whenever its cost was no higher than the current one's.  On open ground every plan costs 0,
// so every plan was adopted -- 11 to 15 per 15 s episode in the planning simulator, some with a
// cusp the previous one did not have.  A* started from a slightly different pose is free to
// pick a different shape, and the MPC was handed each one.
//
// Now (Nav2's "consistent replanning, or if the path becomes invalid"): the plan in hand is
// kept while it is still good, and replaced only when
//   - there is none, the escape goal changed, or the robot has left it (forced),
//   - something now lies on what is left of it (blocked: the cheaper plan wins, as before),
//   - it has been driven for max_age_sec and the new one is nearly the same plan (refresh), or
//   - it has been driven for force_refresh_age_sec (refresh whatever its shape).
// "Nearly the same" is the switching cost: mean gap between the two plans over the next
// compare_length_m, plus a penalty for a different number of cusps or a different starting
// direction.  Freespace keeps planning; its plans are the spare that is ready when needed.
//
// Map-free and ROS-free, so it can be unit tested.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace autoware::stuck_recovery_supervisor::plan_switch
{

struct Point2
{
  double x{0.0};
  double y{0.0};
};

struct Params
{
  bool enable{true};                   // false: the old rule (ties go to the newest plan)
  double tie_epsilon{0.01};            // optimizer.tie_epsilon
  double max_age_sec{8.0};             // a similar plan may refresh the one in hand after this
  double force_refresh_age_sec{20.0};  // any acceptable plan may, after this
  double max_deviation_m{0.5};         // robot this far from the plan: take a fresh one
  double compare_length_m{3.0};        // how much of the new plan is compared with the old
  double geometry_weight{1.0};         // switching cost per metre of mean gap
  double cusp_penalty{1.0};            // per cusp more or fewer, and for a reversed start
  double refresh_max_switch_cost{0.3};  // a refresh only to a plan at most this different
};

/// Everything the decision needs about the plan in hand and the candidate.
struct Situation
{
  bool has_current{false};
  bool goal_changed{false};    // escape goal re-published since the plan in hand was adopted
  bool current_clear{true};    // nothing new on what is left of it, and the brake is not on
  double deviation_m{0.0};     // robot to the segment being driven
  double age_sec{0.0};         // since the plan in hand was adopted
  double cost_new{0.0};        // optimizer cost of the candidate (incl. stop penalty)
  double cost_now{0.0};        // optimizer cost of the segment being driven
  double switch_cost{0.0};     // see switching_cost()
};

enum class Reason {
  NONE_ADOPTED,
  GOAL_CHANGED,
  OFF_PLAN,
  CURRENT_BLOCKED,
  REFRESH,
  FORCED_REFRESH,
  LEGACY,
  KEEP_HOLD,       // the plan in hand is clear and not old: keep it
  KEEP_DIFFERENT,  // old enough to refresh, but the candidate is a different plan
  KEEP_WORSE,      // the candidate costs more
};

struct Decision
{
  bool take{false};
  Reason reason{Reason::KEEP_HOLD};
};

inline const char * to_string(const Reason r)
{
  switch (r) {
    case Reason::NONE_ADOPTED:
      return "nothing adopted yet";
    case Reason::GOAL_CHANGED:
      return "escape goal changed";
    case Reason::OFF_PLAN:
      return "robot left the plan";
    case Reason::CURRENT_BLOCKED:
      return "plan in hand is blocked";
    case Reason::REFRESH:
      return "refresh to a similar plan";
    case Reason::FORCED_REFRESH:
      return "plan in hand too old";
    case Reason::LEGACY:
      return "ties go to the newest (hold disabled)";
    case Reason::KEEP_HOLD:
      return "plan in hand still clear";
    case Reason::KEEP_DIFFERENT:
      return "candidate too different to refresh to";
    case Reason::KEEP_WORSE:
      return "candidate costs more";
  }
  return "?";
}

inline Decision decide(const Situation & s, const Params & p)
{
  const bool not_worse = s.cost_new <= s.cost_now + p.tie_epsilon;
  if (!s.has_current) {
    return {true, Reason::NONE_ADOPTED};
  }
  if (!p.enable) {
    return {not_worse, not_worse ? Reason::LEGACY : Reason::KEEP_WORSE};
  }
  if (s.goal_changed) {
    return {true, Reason::GOAL_CHANGED};
  }
  if (s.deviation_m > p.max_deviation_m) {
    return {true, Reason::OFF_PLAN};
  }
  if (!s.current_clear || s.cost_now > 0.0) {
    // Safety before smoothness: any acceptable plan no worse than a blocked one replaces it,
    // whatever its shape.  Blocked means ANY obstruction, not "more than tie_epsilon": the
    // recovery AEB brakes for a few footprint samples (J 0.003 in the simulator), and a plan
    // the brake is holding the robot on is not one to keep.
    return {not_worse, not_worse ? Reason::CURRENT_BLOCKED : Reason::KEEP_WORSE};
  }
  if (!not_worse) {
    return {false, Reason::KEEP_WORSE};
  }
  if (s.age_sec >= p.force_refresh_age_sec) {
    return {true, Reason::FORCED_REFRESH};
  }
  if (s.age_sec >= p.max_age_sec) {
    if (s.switch_cost <= p.refresh_max_switch_cost) {
      return {true, Reason::REFRESH};
    }
    return {false, Reason::KEEP_DIFFERENT};
  }
  return {false, Reason::KEEP_HOLD};
}

/// Switching cost: mean gap (m) between the plans, plus cusp_penalty per cusp of difference
/// and once more when the candidate starts in the other direction.
inline double switching_cost(
  const double mean_gap_m, const int cusps_new, const int cusps_now, const bool direction_differs,
  const Params & p)
{
  const double cusps = static_cast<double>(std::abs(cusps_new - cusps_now));
  return p.geometry_weight * mean_gap_m + p.cusp_penalty * (cusps + (direction_differs ? 1.0 : 0.0));
}

inline double distance_to_polyline(const Point2 & q, const std::vector<Point2> & line)
{
  if (line.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  if (line.size() == 1) {
    return std::hypot(q.x - line.front().x, q.y - line.front().y);
  }
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i + 1 < line.size(); ++i) {
    const auto & a = line[i];
    const auto & b = line[i + 1];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double l2 = dx * dx + dy * dy;
    const double t =
      l2 <= 0.0 ? 0.0 : std::clamp(((q.x - a.x) * dx + (q.y - a.y) * dy) / l2, 0.0, 1.0);
    best = std::min(best, std::hypot(q.x - (a.x + t * dx), q.y - (a.y + t * dy)));
  }
  return best;
}

/// Mean distance from the candidate's first `length_m` (sampled every `step_m` of arc) to the
/// plan in hand.  Infinity when either is empty.
inline double mean_gap(
  const std::vector<Point2> & candidate, const std::vector<Point2> & current, const double length_m,
  const double step_m = 0.25)
{
  if (candidate.empty() || current.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  double sum = distance_to_polyline(candidate.front(), current);
  size_t n = 1;
  double arc = 0.0;
  double next = step_m;
  for (size_t i = 0; i + 1 < candidate.size() && arc < length_m; ++i) {
    const auto & a = candidate[i];
    const auto & b = candidate[i + 1];
    const double seg = std::hypot(b.x - a.x, b.y - a.y);
    while (seg > 0.0 && next <= arc + seg && next <= length_m) {
      const double t = (next - arc) / seg;
      sum += distance_to_polyline({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)}, current);
      ++n;
      next += step_m;
    }
    arc += seg;
  }
  return sum / static_cast<double>(n);
}

}  // namespace autoware::stuck_recovery_supervisor::plan_switch

#endif  // AUTOWARE__STUCK_RECOVERY_SUPERVISOR__PLAN_SWITCH_HPP_
