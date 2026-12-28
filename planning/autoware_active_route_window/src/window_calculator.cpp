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

#include "autoware/active_route_window/window_calculator.hpp"

#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_core/primitives/CompoundPolygon.h>
#include <lanelet2_core/primitives/Polygon.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace autoware::active_route_window
{
namespace
{
constexpr double kSampleStepM = 0.5;
// Where across the lanelet to sample, as a fraction of the way from the left to the right bound.
// 0.1/0.9 keep the samples ~10 % of the width inside the bounds, so a shared bound is not overlap.
constexpr double kAcross[] = {0.1, 0.5, 0.9};

lanelet::BasicPoint2d point_at(const lanelet::ConstLineString2d & line, const double fraction)
{
  const double length = lanelet::geometry::length(line);
  return lanelet::geometry::interpolatedPointAtDistance(line, fraction * length);
}

std::vector<lanelet::BasicPoint2d> inner_samples(const lanelet::ConstLanelet & llt)
{
  const auto left = llt.leftBound2d();
  const auto right = llt.rightBound2d();
  const double longest =
    std::max(lanelet::geometry::length(left), lanelet::geometry::length(right));
  const auto steps = static_cast<size_t>(std::max(2.0, std::ceil(longest / kSampleStepM)));
  std::vector<lanelet::BasicPoint2d> samples;
  samples.reserve((steps + 1) * std::size(kAcross));
  for (size_t k = 0; k <= steps; ++k) {
    const double t = static_cast<double>(k) / static_cast<double>(steps);
    const auto l = point_at(left, t);
    const auto r = point_at(right, t);
    for (const double f : kAcross) {
      samples.emplace_back(l + f * (r - l));
    }
  }
  return samples;
}

// Even-odd rule: works on self-intersecting polygons too.
bool inside(const lanelet::BasicPoint2d & p, const lanelet::BasicPolygon2d & polygon)
{
  bool in = false;
  const size_t n = polygon.size();
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const auto & a = polygon.at(i);
    const auto & b = polygon.at(j);
    if ((a.y() > p.y()) != (b.y() > p.y())) {
      const double x = a.x() + (p.y() - a.y()) * (b.x() - a.x()) / (b.y() - a.y());
      if (p.x() < x) {
        in = !in;
      }
    }
  }
  return in;
}

bool any_inside(const lanelet::ConstLanelet & from, const lanelet::ConstLanelet & into)
{
  const auto polygon = into.polygon2d().basicPolygon();
  if (polygon.size() < 3) {
    return false;
  }
  const auto samples = inner_samples(from);
  return std::any_of(samples.begin(), samples.end(), [&](const auto & p) {
    return inside(p, polygon);
  });
}
}  // namespace

bool lanelets_overlap(const lanelet::ConstLanelet & a, const lanelet::ConstLanelet & b)
{
  return any_inside(a, b) || any_inside(b, a);
}

ConflictMatrix compute_conflicts(const std::vector<lanelet::ConstLanelet> & segment_lanelets)
{
  const size_t n = segment_lanelets.size();
  ConflictMatrix conflicts(n, std::vector<bool>(n, false));
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = i + 2; j < n; ++j) {
      const bool overlap = lanelets_overlap(segment_lanelets.at(i), segment_lanelets.at(j));
      conflicts.at(i).at(j) = overlap;
      conflicts.at(j).at(i) = overlap;
    }
  }
  return conflicts;
}

std::optional<size_t> select_ego_segment(
  const std::vector<double> & distances_m, const std::optional<size_t> & previous,
  const double tie_tolerance_m, const double max_drift_m, const double max_distance_m)
{
  if (distances_m.empty()) {
    return std::nullopt;
  }
  const size_t n = distances_m.size();

  if (previous && *previous < n) {
    const size_t p = *previous;
    // One back, one ahead -- never further.  Two ahead let ego skip the U-turn lanelet: reversing
    // along hibikino_kanan's 347, ego drifted within 0.5 m of 195 (the return leg, two segments
    // on, 1.4 m beside it), was moved onto 195, and the window dropped 347 under it.  At 10 Hz no
    // lanelet is short enough to be crossed within one cycle; a real jump is a relocalisation.
    const size_t begin = p > 0 ? p - 1 : 0;
    const size_t end = std::min(n, p + 2);
    double local_min = std::numeric_limits<double>::max();
    for (size_t i = begin; i < end; ++i) {
      local_min = std::min(local_min, distances_m.at(i));
    }
    if (local_min <= max_drift_m) {
      // The furthest along the route that ego is on: hand over at a seam as soon as ego reaches it.
      for (size_t i = end; i-- > p;) {
        if (distances_m.at(i) <= local_min + tie_tolerance_m) {
          return i;
        }
      }
      return begin;  // only the one behind is near: ego went backwards along the route
    }
    // Ego is off all of them (relocalised): search the whole route below.
  }

  const double min_distance = *std::min_element(distances_m.begin(), distances_m.end());
  if (min_distance > max_distance_m) {
    return std::nullopt;
  }
  const auto is_candidate = [&](const size_t i) {
    return distances_m.at(i) <= min_distance + tie_tolerance_m;
  };
  if (previous) {
    for (size_t i = std::min(*previous, n); i < n; ++i) {
      if (is_candidate(i)) {
        return i;
      }
    }
  }
  for (size_t i = 0; i < n; ++i) {
    if (is_candidate(i)) {
      return i;
    }
  }
  return std::nullopt;
}

Window compute_window(
  const size_t ego_segment, const double ego_arc_m, const std::vector<double> & segment_lengths_m,
  const ConflictMatrix & conflicts, const double backward_m, const double forward_m,
  const double min_forward_m, const double min_backward_m)
{
  const size_t n = segment_lengths_m.size();
  Window window{ego_segment, ego_segment};
  if (ego_segment >= n) {
    return window;
  }
  const auto conflict = [&](const size_t i, const size_t j) {
    return i < conflicts.size() && j < conflicts.at(i).size() && conflicts.at(i).at(j);
  };

  // Behind: always backward_m worth.  The lanelets ego has just left carry the drivable area its
  // body still sweeps -- dropping the one before a tight U-turn the moment ego entered the U-turn
  // left the footprint outside the drivable area and path_optimizer stopped the robot there.
  double behind = std::max(0.0, ego_arc_m);
  for (size_t i = ego_segment; i-- > 0 && behind < backward_m;) {
    // The cut ahead was lifted early for the pass ego is on now: do not take the other one back in.
    bool under_later_pass = false;
    for (size_t j = i + 2; j <= ego_segment; ++j) {
      under_later_pass = under_later_pass || conflict(i, j);
    }
    if (under_later_pass && min_forward_m > 0.0 && behind >= min_backward_m) {
      break;
    }
    window.begin = i;
    behind += segment_lengths_m.at(i);
  }

  // Ahead: stop before a segment that lies over any earlier one in the window.  The cut lifts as
  // ego moves on and the overlapped segment falls out of the window behind.
  double ahead = std::max(0.0, segment_lengths_m.at(ego_segment) - ego_arc_m);
  for (size_t j = ego_segment + 1; j < n && ahead < forward_m; ++j) {
    std::optional<size_t> overlapped;  // the last one in the window that j lies over
    for (size_t i = window.begin; i + 2 <= j; ++i) {
      if (conflict(i, j)) {
        overlapped = i;
      }
    }
    if (overlapped) {
      // About to run out of road: on a short loop the overlapped segment never gets backward_m
      // behind, and ego would stand at the cut for good.  Give up road behind instead, as long as
      // min_backward_m of it stays for the drivable area under the body.
      double left_behind = -std::numeric_limits<double>::max();
      if (*overlapped < ego_segment) {
        left_behind = std::max(0.0, ego_arc_m);
        for (size_t i = *overlapped + 1; i < ego_segment; ++i) {
          left_behind += segment_lengths_m.at(i);
        }
      }
      if (ahead >= min_forward_m || left_behind < min_backward_m) {
        break;
      }
      window.begin = *overlapped + 1;
    }
    window.end = j;
    ahead += segment_lengths_m.at(j);
  }
  return window;
}

}  // namespace autoware::active_route_window
