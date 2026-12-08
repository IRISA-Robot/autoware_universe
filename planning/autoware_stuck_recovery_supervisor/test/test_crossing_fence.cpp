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

#include "autoware/stuck_recovery_supervisor/crossing_fence.hpp"

#include <gtest/gtest.h>

#include <vector>

using autoware::stuck_recovery_supervisor::crossing_fence::first_fence_touch;
using autoware::stuck_recovery_supervisor::crossing_fence::Kind;
using autoware::stuck_recovery_supervisor::crossing_fence::RouteSegment;
using autoware::stuck_recovery_supervisor::crossing_fence::select_fence;

namespace
{
RouteSegment seg(int64_t id, Kind kind, double length = 10.0)
{
  RouteSegment s;
  s.lanelets.push_back({id, kind});
  s.length_m = length;
  return s;
}
// road 1 -> road 2 -> pre 3 -> crossing 4 -> road 5 -> pre 6 -> crossing 7
std::vector<RouteSegment> route()
{
  return {seg(1, Kind::NONE), seg(2, Kind::NONE), seg(3, Kind::PRE), seg(4, Kind::CROSSING),
          seg(5, Kind::NONE), seg(6, Kind::PRE),  seg(7, Kind::CROSSING)};
}
}  // namespace

TEST(CrossingFence, PreAheadIsTheFence)
{
  const auto f = select_fence(route(), 0, {1}, 80.0);
  ASSERT_EQ(f.fence_ids, (std::vector<int64_t>{3}));
  EXPECT_EQ(f.zone_crossings, (std::vector<int64_t>{4}));
}

TEST(CrossingFence, OnlyTheNearestPreCounts)
{
  const auto f = select_fence(route(), 1, {2}, 80.0);
  EXPECT_EQ(f.fence_ids, (std::vector<int64_t>{3}));
}

TEST(CrossingFence, BumperAlreadyOnThePreIsNotEntering)
{
  // Base on 2, front bumper on 3 at the start: 3 is not a fence, and the episode started on a
  // pre, so the crossing after it is.
  const auto f = select_fence(route(), 1, {2, 3}, 80.0);
  EXPECT_EQ(f.fence_ids, (std::vector<int64_t>{4}));
  EXPECT_EQ(f.zone_crossings, (std::vector<int64_t>{4}));
}

TEST(CrossingFence, StartedOnPreFencesItsCrossing)
{
  const auto f = select_fence(route(), 2, {3}, 80.0);
  EXPECT_EQ(f.fence_ids, (std::vector<int64_t>{4}));
}

TEST(CrossingFence, RecoveryOnTheCrossingIsFreeUntilTheNextPre)
{
  // Stuck on the zebra 4: the pre 3 behind it never counts, the crossing itself does not
  // either -- the next pre 6 is the fence.
  const auto f = select_fence(route(), 3, {4}, 80.0);
  EXPECT_EQ(f.fence_ids, (std::vector<int64_t>{6}));
  EXPECT_EQ(f.zone_crossings, (std::vector<int64_t>{7}));
}

TEST(CrossingFence, ReversingOverThePreBehindIsNotStopped)
{
  // Zebra 4 with the rear bumper on pre 3: 3 is behind the start segment and touched anyway.
  const auto f = select_fence(route(), 3, {3, 4}, 80.0);
  EXPECT_EQ(f.fence_ids, (std::vector<int64_t>{6}));
}

TEST(CrossingFence, BeyondLookaheadNoFence)
{
  const auto f = select_fence(route(), 0, {1}, 5.0);
  EXPECT_TRUE(f.fence_ids.empty());
}

TEST(CrossingFence, NeighbourPreInTheSegmentCounts)
{
  auto r = route();
  r[1].lanelets.push_back({20, Kind::PRE});  // a pre beside ego's own lanelet
  const auto f = select_fence(r, 1, {2}, 80.0);
  EXPECT_EQ(f.fence_ids, (std::vector<int64_t>{20}));
}

TEST(CrossingFence, NoCrossingOnRoute)
{
  const std::vector<RouteSegment> r{seg(1, Kind::NONE), seg(2, Kind::NONE)};
  EXPECT_TRUE(select_fence(r, 0, {1}, 80.0).fence_ids.empty());
  EXPECT_TRUE(select_fence(r, 5, {}, 80.0).fence_ids.empty());
}

TEST(CrossingFence, FirstTouch)
{
  EXPECT_EQ(first_fence_touch({false, true, true}, 0), 1u);
  EXPECT_EQ(first_fence_touch({true, false, true}, 1), 2u);
  EXPECT_EQ(first_fence_touch({false, false}, 0), 2u);
}
