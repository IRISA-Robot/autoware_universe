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

#include "autoware/stuck_recovery_supervisor/plan_switch.hpp"

#include <gtest/gtest.h>

#include <vector>

using autoware::stuck_recovery_supervisor::plan_switch::decide;
using autoware::stuck_recovery_supervisor::plan_switch::mean_gap;
using autoware::stuck_recovery_supervisor::plan_switch::Params;
using autoware::stuck_recovery_supervisor::plan_switch::Point2;
using autoware::stuck_recovery_supervisor::plan_switch::Reason;
using autoware::stuck_recovery_supervisor::plan_switch::Situation;
using autoware::stuck_recovery_supervisor::plan_switch::switching_cost;

namespace
{
Situation clear_and_young()
{
  Situation s;
  s.has_current = true;
  s.age_sec = 2.0;
  return s;
}
std::vector<Point2> line(double y, double length = 5.0)
{
  std::vector<Point2> pts;
  for (double x = 0.0; x <= length + 1e-9; x += 0.5) {
    pts.push_back({x, y});
  }
  return pts;
}
}  // namespace

TEST(PlanSwitch, FirstPlanIsTaken)
{
  const auto d = decide(Situation{}, Params{});
  EXPECT_TRUE(d.take);
  EXPECT_EQ(d.reason, Reason::NONE_ADOPTED);
}

TEST(PlanSwitch, ClearYoungPlanIsKeptOnATie)
{
  // The case that made the path jump: both cost 0, the newest used to win.
  const auto d = decide(clear_and_young(), Params{});
  EXPECT_FALSE(d.take);
  EXPECT_EQ(d.reason, Reason::KEEP_HOLD);
}

TEST(PlanSwitch, LegacyRuleWhenDisabled)
{
  Params p;
  p.enable = false;
  EXPECT_TRUE(decide(clear_and_young(), p).take);
}

TEST(PlanSwitch, NewGoalIsTakenAtOnce)
{
  auto s = clear_and_young();
  s.goal_changed = true;
  s.switch_cost = 5.0;
  EXPECT_EQ(decide(s, Params{}).reason, Reason::GOAL_CHANGED);
}

TEST(PlanSwitch, RobotOffThePlanTakesAFreshOne)
{
  auto s = clear_and_young();
  s.deviation_m = 0.8;
  EXPECT_EQ(decide(s, Params{}).reason, Reason::OFF_PLAN);
}

TEST(PlanSwitch, BlockedBeyondTheBrakeWindowIsReplacedWhateverItsShape)
{
  auto s = clear_and_young();
  s.current_clear = false;  // obstacle further along, cost_now still 0
  s.switch_cost = 3.0;
  const auto d = decide(s, Params{});
  EXPECT_TRUE(d.take);
  EXPECT_EQ(d.reason, Reason::CURRENT_BLOCKED);
}

TEST(PlanSwitch, AnyObstructionCountsAsBlocked)
{
  // A few footprint samples on an obstacle -- below tie_epsilon, but the brake stops for it.
  auto s = clear_and_young();
  s.cost_now = 0.003;
  s.switch_cost = 0.5;
  EXPECT_EQ(decide(s, Params{}).reason, Reason::CURRENT_BLOCKED);
}

TEST(PlanSwitch, BlockedPlanIsNotSwappedForAWorseOne)
{
  auto s = clear_and_young();
  s.cost_now = 0.4;
  s.cost_new = 0.9;  // e.g. needs a stop to change direction
  EXPECT_FALSE(decide(s, Params{}).take);
}

TEST(PlanSwitch, OldPlanRefreshesToASimilarOne)
{
  auto s = clear_and_young();
  s.age_sec = 9.0;
  s.switch_cost = 0.1;
  EXPECT_EQ(decide(s, Params{}).reason, Reason::REFRESH);
}

TEST(PlanSwitch, OldPlanDoesNotRefreshToADifferentShape)
{
  auto s = clear_and_young();
  s.age_sec = 9.0;
  s.switch_cost = 1.0;  // a cusp more
  EXPECT_EQ(decide(s, Params{}).reason, Reason::KEEP_DIFFERENT);
}

TEST(PlanSwitch, VeryOldPlanRefreshesWhateverTheShape)
{
  auto s = clear_and_young();
  s.age_sec = 21.0;
  s.switch_cost = 2.0;
  EXPECT_EQ(decide(s, Params{}).reason, Reason::FORCED_REFRESH);
}

TEST(PlanSwitch, SwitchingCost)
{
  const Params p;
  EXPECT_DOUBLE_EQ(switching_cost(0.2, 0, 0, false, p), 0.2);
  EXPECT_DOUBLE_EQ(switching_cost(0.0, 1, 0, false, p), 1.0);
  EXPECT_DOUBLE_EQ(switching_cost(0.0, 0, 0, true, p), 1.0);
}

TEST(PlanSwitch, MeanGap)
{
  EXPECT_NEAR(mean_gap(line(0.0), line(0.0), 3.0), 0.0, 1e-9);
  EXPECT_NEAR(mean_gap(line(0.3), line(0.0), 3.0), 0.3, 1e-9);
  // Only the first 3 m of the candidate count.
  auto bent = line(0.0, 3.0);
  bent.push_back({3.0, 5.0});
  EXPECT_NEAR(mean_gap(bent, line(0.0), 3.0), 0.0, 1e-9);
  EXPECT_TRUE(std::isinf(mean_gap({}, line(0.0), 3.0)));
}
