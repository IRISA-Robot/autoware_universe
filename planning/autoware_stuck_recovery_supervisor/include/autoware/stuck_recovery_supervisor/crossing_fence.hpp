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

#ifndef AUTOWARE__STUCK_RECOVERY_SUPERVISOR__CROSSING_FENCE_HPP_
#define AUTOWARE__STUCK_RECOVERY_SUPERVISOR__CROSSING_FENCE_HPP_

// [CROSSING-FENCE 2026-12-08] Recovery never carries the robot INTO a pre_road_crossing /
// pre_common_crossing lanelet, nor from such a pre onto its crossing.  Both moves are lane
// driving's, so the light, the FSM gate, the vehicle check and the common_crossing area check
// decide them.  Recovery ON a crossing (robot stuck on the zebra) is untouched.
//
// This header is the map-free part: which route lanelets fence an episode in.  The geometry
// (footprint against lanelet polygons) lives in the node.

#include <cstddef>
#include <cstdint>
#include <unordered_set>
#include <vector>

namespace autoware::stuck_recovery_supervisor::crossing_fence
{

enum class Kind { NONE, PRE, CROSSING };

struct RouteLanelet
{
  int64_t id{0};
  Kind kind{Kind::NONE};
};

struct RouteSegment
{
  std::vector<RouteLanelet> lanelets;  // every primitive of the segment
  double length_m{0.0};                // length of its preferred lanelet
};

struct FenceSelection
{
  std::vector<int64_t> fence_ids;      // touching one of these ends the manoeuvre
  std::vector<int64_t> zone_crossings; // the crossing(s) behind the fence (latch release)
};

/**
 * @brief Pick the lanelets that fence a recovery episode in.
 * @param segments the route, in driving order
 * @param start_segment index of the segment ego stands in when the episode starts
 * @param touched_at_start lanelets the robot's footprint already touches at the start: never
 *        a fence for this episode (a robot standing on a pre is not "entering" it)
 * @param max_ahead_m stop looking this far along the route past the start segment
 *
 * The first segment ahead holding a fence lanelet ends the search: recovery cannot reach a
 * later one without first touching that one.  Lanelets before start_segment never count, so a
 * recovery on a zebra that reverses over the pre behind it is not stopped there.
 */
inline FenceSelection select_fence(
  const std::vector<RouteSegment> & segments, size_t start_segment,
  const std::vector<int64_t> & touched_at_start, double max_ahead_m)
{
  FenceSelection out;
  if (start_segment >= segments.size()) {
    return out;
  }
  const std::unordered_set<int64_t> touched(touched_at_start.begin(), touched_at_start.end());

  // Episode started with any part of the robot on a pre ahead (base_link on it -- only where
  // the pre is not disable_recovery -- or just the front bumper, base_link still behind it):
  // the crossing after it is the fence.  Recovery may finish its manoeuvre in the pre, but the
  // step onto the crossing is lane driving's.  The bumper case is why every segment from the
  // start is looked at, not only ego's own.
  bool started_on_pre = false;
  for (size_t k = start_segment; k < segments.size() && !started_on_pre; ++k) {
    for (const auto & ll : segments[k].lanelets) {
      if (ll.kind == Kind::PRE && touched.count(ll.id) > 0) {
        started_on_pre = true;
        break;
      }
    }
  }

  double ahead = 0.0;
  size_t fence_segment = segments.size();
  for (size_t k = start_segment; k < segments.size(); ++k) {
    if (k > start_segment) {
      if (ahead > max_ahead_m) {
        break;
      }
      ahead += segments[k].length_m;
    }
    for (const auto & ll : segments[k].lanelets) {
      if (touched.count(ll.id) > 0) {
        continue;
      }
      const bool fence =
        ll.kind == Kind::PRE || (ll.kind == Kind::CROSSING && started_on_pre);
      if (fence) {
        out.fence_ids.push_back(ll.id);
      }
    }
    if (!out.fence_ids.empty()) {
      fence_segment = k;
      break;
    }
  }
  if (out.fence_ids.empty()) {
    return out;
  }

  // The zone behind the fence: the crossing lanelets of the segment(s) right after it (or the
  // fence itself, when the fence is a crossing).  Lane driving carrying the robot onto one of
  // them releases the latch.
  for (const auto & ll : segments[fence_segment].lanelets) {
    if (ll.kind == Kind::CROSSING) {
      out.zone_crossings.push_back(ll.id);
    }
  }
  for (size_t k = fence_segment + 1; k < segments.size() && out.zone_crossings.empty(); ++k) {
    bool still_pre = false;
    for (const auto & ll : segments[k].lanelets) {
      if (ll.kind == Kind::CROSSING) {
        out.zone_crossings.push_back(ll.id);
      } else if (ll.kind == Kind::PRE) {
        still_pre = true;
      }
    }
    if (out.zone_crossings.empty() && !still_pre) {
      break;  // the pre leads to no crossing on this route
    }
  }
  return out;
}

/**
 * @brief Index of the first trajectory point whose footprint touches the fence, searching from
 *        `from`; `touches.size()` if none does.
 */
inline size_t first_fence_touch(const std::vector<bool> & touches, size_t from)
{
  for (size_t i = from; i < touches.size(); ++i) {
    if (touches[i]) {
      return i;
    }
  }
  return touches.size();
}

}  // namespace autoware::stuck_recovery_supervisor::crossing_fence

#endif  // AUTOWARE__STUCK_RECOVERY_SUPERVISOR__CROSSING_FENCE_HPP_
