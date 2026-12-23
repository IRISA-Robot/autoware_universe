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

#include "autoware/turn_in_place_supervisor/decision.hpp"

#include "autoware/turn_in_place_supervisor/geometry.hpp"

#include <gtest/gtest.h>

#include <cmath>

using autoware::turn_in_place_supervisor::DecisionInput;
using autoware::turn_in_place_supervisor::DecisionParams;
using autoware::turn_in_place_supervisor::ExecutorState;
using autoware::turn_in_place_supervisor::kDirectionCcw;
using autoware::turn_in_place_supervisor::kDirectionCw;
using autoware::turn_in_place_supervisor::SupervisorState;
using autoware::turn_in_place_supervisor::TurnInPlaceDecision;

namespace
{
constexpr double kDeg = M_PI / 180.0;

DecisionInput standing(double now, double yaw_error_deg)
{
  DecisionInput in;
  in.now = now;
  in.autonomous = true;
  in.route_valid = true;
  in.yaw_error = yaw_error_deg * kDeg;
  in.route_yaw = 0.0;
  in.speed = 0.0;
  in.ccw_clear = true;
  in.cw_clear = true;
  return in;
}

// Drives the decision from MONITOR into TURNING with a standing robot and a free area.
void into_turning(TurnInPlaceDecision & d, double yaw_error_deg)
{
  d.step(standing(0.0, yaw_error_deg));  // 1st cycle over the trigger
  d.step(standing(1.0, yaw_error_deg));  // 2nd -> REQUEST_STOP
  d.step(standing(2.0, yaw_error_deg));  // standing -> CHECK_CLEARANCE
  d.step(standing(3.0, yaw_error_deg));  // free -> TURNING
}
}  // namespace

TEST(Decision, ConfirmedAfterTriggerConfirmSecButHeldAtOnce)
{
  TurnInPlaceDecision d{DecisionParams{}};  // trigger_confirm_sec 0.3
  auto out = d.step(standing(0.0, 85.0));
  EXPECT_EQ(out.state, SupervisorState::MONITOR);
  EXPECT_TRUE(out.hold_vehicle);  // held from the very first cycle
  out = d.step(standing(0.1, 20.0));  // back under: confirmation restarts, hold released
  EXPECT_FALSE(out.hold_vehicle);
  out = d.step(standing(0.2, 85.0));
  out = d.step(standing(0.4, 85.0));
  EXPECT_EQ(out.state, SupervisorState::MONITOR);  // 0.2 s over
  out = d.step(standing(0.5, 85.0));
  EXPECT_EQ(out.state, SupervisorState::REQUEST_STOP);  // 0.3 s over
  EXPECT_TRUE(out.hold_vehicle);
}

TEST(Decision, HeldBeforeAutonomousWhenHeadingIsOff)
{
  // Not engaged yet: no turn, but the robot is already held so that engaging cannot move it
  // the wrong way.
  TurnInPlaceDecision d{DecisionParams{}};
  auto in = standing(0.0, 170.0);
  in.autonomous = false;
  auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::MONITOR);
  EXPECT_TRUE(out.hold_vehicle);
  EXPECT_FALSE(out.command_active);
  in.yaw_error = 5.0 * M_PI / 180.0;
  EXPECT_FALSE(d.step(in).hold_vehicle);
}

TEST(Decision, UnderTheTriggerNeverActs)
{
  TurnInPlaceDecision d{DecisionParams{}};
  for (int i = 0; i < 10; ++i) {
    EXPECT_EQ(d.step(standing(i, 75.0)).state, SupervisorState::MONITOR);
  }
}

TEST(Decision, MovingRobotIsStoppedFirst)
{
  TurnInPlaceDecision d{DecisionParams{}};
  auto moving = standing(0.0, 170.0);
  moving.speed = 1.0;
  d.step(moving);
  moving.now = 1.0;
  auto out = d.step(moving);
  ASSERT_EQ(out.state, SupervisorState::REQUEST_STOP);
  EXPECT_TRUE(out.hold_vehicle);
  EXPECT_FALSE(out.command_active);
  moving.now = 2.0;
  EXPECT_EQ(d.step(moving).state, SupervisorState::REQUEST_STOP);  // still rolling
  out = d.step(standing(3.0, 170.0));
  EXPECT_EQ(out.state, SupervisorState::CHECK_CLEARANCE);
}

TEST(Decision, NeverStoppingTimesOut)
{
  DecisionParams p;
  p.stop_timeout_sec = 5.0;
  TurnInPlaceDecision d{p};
  auto moving = standing(0.0, 170.0);
  moving.speed = 1.0;
  for (int i = 0; i <= 8; ++i) {
    moving.now = i;
    d.step(moving);
  }
  EXPECT_EQ(d.state(), SupervisorState::ERROR);
}

TEST(Decision, TurnsTheShortWayWhenFree)
{
  TurnInPlaceDecision d{DecisionParams{}};
  into_turning(d, 120.0);  // route is 120 deg to the left: CCW is short
  auto out = d.step(standing(4.0, 120.0));
  EXPECT_EQ(out.state, SupervisorState::TURNING);
  EXPECT_TRUE(out.command_active);
  EXPECT_EQ(out.direction, kDirectionCcw);

  TurnInPlaceDecision d2{DecisionParams{}};
  into_turning(d2, -120.0);
  EXPECT_EQ(d2.step(standing(4.0, -120.0)).direction, kDirectionCw);
}

TEST(Decision, ShortWayBlockedTurnsTheOtherWay)
{
  TurnInPlaceDecision d{DecisionParams{}};
  d.step(standing(0.0, 120.0));
  d.step(standing(1.0, 120.0));
  d.step(standing(2.0, 120.0));
  auto in = standing(3.0, 120.0);
  in.ccw_clear = false;
  const auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::TURNING);
  EXPECT_EQ(out.direction, kDirectionCw);
}

TEST(Decision, BothSidesBlockedWaitsThenTimesOut)
{
  DecisionParams p;
  p.clearance_timeout_sec = 10.0;
  TurnInPlaceDecision d{p};
  d.step(standing(0.0, 180.0));
  d.step(standing(1.0, 180.0));
  d.step(standing(2.0, 180.0));
  auto blocked = standing(3.0, 180.0);
  blocked.ccw_clear = false;
  blocked.cw_clear = false;
  auto out = d.step(blocked);
  EXPECT_EQ(out.state, SupervisorState::CHECK_CLEARANCE);
  EXPECT_TRUE(out.hold_vehicle);
  EXPECT_FALSE(out.command_active);
  blocked.now = 8.0;
  EXPECT_EQ(d.step(blocked).state, SupervisorState::CHECK_CLEARANCE);
  // Freed before the timeout: the turn goes ahead (obstacles, not the road: no back-up).
  blocked.now = 9.0;
  blocked.cw_clear = true;
  EXPECT_EQ(d.step(blocked).state, SupervisorState::TURNING);

  TurnInPlaceDecision d2{p};
  d2.step(standing(0.0, 180.0));
  d2.step(standing(1.0, 180.0));
  d2.step(standing(2.0, 180.0));
  blocked.cw_clear = false;
  for (int i = 3; i <= 14; ++i) {
    blocked.now = i;
    d2.step(blocked);
  }
  EXPECT_EQ(d2.state(), SupervisorState::ERROR);
}

TEST(Decision, TurnDoneCoolsDownThenHandsBack)
{
  DecisionParams p;
  p.cooldown_sec = 3.0;
  TurnInPlaceDecision d{p};
  into_turning(d, 170.0);
  auto in = standing(4.0, 5.0);
  in.executor_fresh = true;
  in.executor_state = ExecutorState::DONE;
  auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::COOLDOWN);
  EXPECT_TRUE(out.hold_vehicle);
  EXPECT_FALSE(out.command_active);
  in.now = 6.0;
  EXPECT_EQ(d.step(in).state, SupervisorState::COOLDOWN);
  in.now = 7.0;
  out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::MONITOR);
  EXPECT_FALSE(out.hold_vehicle);
}

TEST(Decision, ExecutorDoneButHeadingStillOffReChecks)
{
  TurnInPlaceDecision d{DecisionParams{}};
  into_turning(d, 170.0);
  auto in = standing(4.0, 30.0);
  in.executor_fresh = true;
  in.executor_state = ExecutorState::DONE;
  EXPECT_EQ(d.step(in).state, SupervisorState::CHECK_CLEARANCE);
}

TEST(Decision, BlockedDuringTheTurnStopsIt)
{
  TurnInPlaceDecision d{DecisionParams{}};
  into_turning(d, 170.0);  // CCW
  auto in = standing(4.0, 100.0);
  in.executor_fresh = true;
  in.executor_state = ExecutorState::ROTATING;
  in.ccw_clear = false;
  const auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::CHECK_CLEARANCE);
  EXPECT_FALSE(out.command_active);
  EXPECT_TRUE(out.hold_vehicle);
}

TEST(Decision, ExecutorFailureIsAnError)
{
  TurnInPlaceDecision d{DecisionParams{}};
  into_turning(d, 170.0);
  auto in = standing(4.0, 170.0);
  in.executor_fresh = true;
  in.executor_state = ExecutorState::FAILED;
  const auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::ERROR);
  EXPECT_TRUE(out.hold_vehicle);
  EXPECT_FALSE(out.command_active);
}

TEST(Decision, TurnTimesOut)
{
  DecisionParams p;
  p.turn_timeout_sec = 5.0;
  TurnInPlaceDecision d{p};
  into_turning(d, 170.0);
  auto in = standing(0.0, 170.0);
  in.executor_fresh = true;
  in.executor_state = ExecutorState::SWITCHING_MODE;
  for (int i = 4; i <= 10; ++i) {
    in.now = i;
    d.step(in);
  }
  EXPECT_EQ(d.state(), SupervisorState::ERROR);
}

TEST(Decision, ErrorClearsWhenTheHeadingIsFine)
{
  DecisionParams p;
  p.stop_timeout_sec = 1.0;
  TurnInPlaceDecision d{p};
  auto moving = standing(0.0, 170.0);
  moving.speed = 1.0;
  for (int i = 0; i <= 4; ++i) {
    moving.now = i;
    d.step(moving);
  }
  ASSERT_EQ(d.state(), SupervisorState::ERROR);
  EXPECT_EQ(d.step(standing(5.0, 150.0)).state, SupervisorState::ERROR);
  EXPECT_EQ(d.step(standing(6.0, 2.0)).state, SupervisorState::MONITOR);
}

TEST(Decision, LeavingAutonomousOrANewRouteResets)
{
  TurnInPlaceDecision d{DecisionParams{}};
  into_turning(d, 170.0);
  auto in = standing(4.0, 170.0);
  in.autonomous = false;
  auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::MONITOR);
  EXPECT_TRUE(out.hold_vehicle);  // heading still off: keep holding until it is engaged again
  EXPECT_FALSE(out.command_active);

  TurnInPlaceDecision d2{DecisionParams{}};
  into_turning(d2, 170.0);
  auto in2 = standing(4.0, 170.0);
  in2.route_changed = true;
  EXPECT_EQ(d2.step(in2).state, SupervisorState::MONITOR);
}

TEST(Decision, UnknownRouteHeadingNeverTriggers)
{
  TurnInPlaceDecision d{DecisionParams{}};
  auto in = standing(0.0, 170.0);
  in.route_valid = false;
  for (int i = 0; i < 5; ++i) {
    in.now = i;
    EXPECT_EQ(d.step(in).state, SupervisorState::MONITOR);
  }
}

TEST(Decision, NarrowRoadBacksUpToTheTurnSpotThenTurns)
{
  TurnInPlaceDecision d{DecisionParams{}};
  d.step(standing(0.0, 180.0));
  d.step(standing(1.0, 180.0));
  d.step(standing(2.0, 180.0));  // CHECK_CLEARANCE
  auto narrow = standing(3.0, 180.0);
  narrow.ccw_clear = false;
  narrow.cw_clear = false;
  narrow.road_blocks_both = true;
  narrow.turn_spot_found = true;
  auto out = d.step(narrow);
  EXPECT_EQ(out.state, SupervisorState::REVERSING_TO_TURN_SPOT);
  EXPECT_TRUE(out.reverse_active);
  EXPECT_TRUE(out.reverse_to_spot);
  EXPECT_FALSE(out.hold_vehicle);  // the robot must move
  EXPECT_FALSE(out.command_active);

  narrow.now = 4.0;
  narrow.speed = 1.0;
  EXPECT_EQ(d.step(narrow).state, SupervisorState::REVERSING_TO_TURN_SPOT);

  // On the spot and standing: check again, and this time the spin fits.
  auto there = standing(9.0, 180.0);
  there.turn_spot_found = true;
  there.at_turn_spot = true;
  out = d.step(there);
  EXPECT_EQ(out.state, SupervisorState::CHECK_CLEARANCE);
  EXPECT_TRUE(out.hold_vehicle);
  EXPECT_FALSE(out.reverse_active);
  EXPECT_EQ(d.step(standing(9.1, 180.0)).state, SupervisorState::TURNING);
}

TEST(Decision, NoTurnSpotBacksUpTowardsTheGoalUntilOneAppears)
{
  TurnInPlaceDecision d{DecisionParams{}};
  d.step(standing(0.0, 180.0));
  d.step(standing(1.0, 180.0));
  d.step(standing(2.0, 180.0));
  auto narrow = standing(3.0, 180.0);
  narrow.ccw_clear = false;
  narrow.cw_clear = false;
  narrow.road_blocks_both = true;
  narrow.turn_spot_found = false;
  auto out = d.step(narrow);
  EXPECT_EQ(out.state, SupervisorState::REVERSING_TO_TURN_SPOT);
  EXPECT_TRUE(out.reverse_active);
  EXPECT_FALSE(out.reverse_to_spot);  // all the way to the goal
  narrow.now = 20.0;
  narrow.speed = 1.0;
  out = d.step(narrow);
  EXPECT_FALSE(out.reverse_to_spot);
  narrow.now = 21.0;
  narrow.turn_spot_found = true;  // the road widened ahead
  out = d.step(narrow);
  EXPECT_EQ(out.state, SupervisorState::REVERSING_TO_TURN_SPOT);
  EXPECT_TRUE(out.reverse_to_spot);
}

TEST(Decision, ObstaclesAloneNeverStartABackUp)
{
  // Blocked by obstacles but the road is wide enough: wait (still), never back up.
  TurnInPlaceDecision d{DecisionParams{}};
  d.step(standing(0.0, 180.0));
  d.step(standing(1.0, 180.0));
  d.step(standing(2.0, 180.0));
  auto blocked = standing(3.0, 180.0);
  blocked.ccw_clear = false;
  blocked.cw_clear = false;
  blocked.road_blocks_both = false;
  const auto out = d.step(blocked);
  EXPECT_EQ(out.state, SupervisorState::CHECK_CLEARANCE);
  EXPECT_FALSE(out.reverse_active);
  EXPECT_TRUE(out.hold_vehicle);
}

TEST(Decision, BackUpDisabledWaitsInstead)
{
  DecisionParams p;
  p.enable_reverse_to_turn_spot = false;
  TurnInPlaceDecision d{p};
  d.step(standing(0.0, 180.0));
  d.step(standing(1.0, 180.0));
  d.step(standing(2.0, 180.0));
  auto narrow = standing(3.0, 180.0);
  narrow.ccw_clear = false;
  narrow.cw_clear = false;
  narrow.road_blocks_both = true;
  EXPECT_EQ(d.step(narrow).state, SupervisorState::CHECK_CLEARANCE);
}

// ---------------------------------------------------------------------------------------------
// [K-TURN 2026-12-21] turn_mode k_turn: stuck recovery turns the robot around.
namespace
{
using autoware::turn_in_place_supervisor::TurnaroundState;
using autoware::turn_in_place_supervisor::TurnMode;

DecisionParams k_turn_params()
{
  DecisionParams p;
  p.turn_mode = TurnMode::K_TURN;
  p.k_turn_ack_timeout_sec = 3.0;
  p.k_turn_timeout_sec = 120.0;
  p.k_turn_max_attempts = 2;
  return p;
}

// Into K_TURNING with the controller profile in force and the request out (t = 4).
void into_k_turning(TurnInPlaceDecision & d, double yaw_error_deg)
{
  d.step(standing(0.0, yaw_error_deg));
  d.step(standing(1.0, yaw_error_deg));  // REQUEST_STOP
  d.step(standing(2.0, yaw_error_deg));  // CHECK_CLEARANCE
  d.step(standing(3.0, yaw_error_deg));  // K_TURNING, held
  auto in = standing(4.0, yaw_error_deg);
  in.k_turn_profile_ready = true;
  d.step(in);  // request out, released
}

DecisionInput reported(double now, double yaw_error_deg, TurnaroundState s)
{
  auto in = standing(now, yaw_error_deg);
  in.k_turn_profile_ready = true;
  in.turnaround_fresh = true;
  in.turnaround_state = s;
  return in;
}
}  // namespace

TEST(DecisionKTurn, NoSpinSweepNeededAndHeldUntilTheProfileIsInForce)
{
  TurnInPlaceDecision d(k_turn_params());
  d.step(standing(0.0, 180.0));
  d.step(standing(1.0, 180.0));
  d.step(standing(2.0, 180.0));
  auto in = standing(3.0, 180.0);
  in.ccw_clear = in.cw_clear = false;  // the spin sweep is irrelevant to a k-turn
  auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::K_TURNING);
  EXPECT_TRUE(out.hold_vehicle);
  EXPECT_TRUE(out.k_turn_profile);
  EXPECT_FALSE(out.turnaround_active);
  EXPECT_FALSE(out.command_active);  // the spin executor stays idle

  in = standing(3.5, 180.0);
  in.k_turn_profile_ready = true;
  out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::K_TURNING);
  EXPECT_FALSE(out.hold_vehicle);  // released to stuck recovery
  EXPECT_TRUE(out.turnaround_active);
  EXPECT_EQ(out.turnaround_id, 1u);
}

TEST(DecisionKTurn, ProfileNeverInForceIsAnError)
{
  TurnInPlaceDecision d(k_turn_params());
  d.step(standing(0.0, 180.0));
  d.step(standing(1.0, 180.0));
  d.step(standing(2.0, 180.0));
  d.step(standing(3.0, 180.0));
  const auto out = d.step(standing(6.5, 180.0));
  EXPECT_EQ(out.state, SupervisorState::ERROR);
  EXPECT_TRUE(out.hold_vehicle);
}

TEST(DecisionKTurn, DoneWithinTheKTurnDoneAngleCoolsDown)
{
  TurnInPlaceDecision d(k_turn_params());
  into_k_turning(d, 180.0);
  auto out = d.step(reported(10.0, 180.0, TurnaroundState::ACTIVE));
  EXPECT_EQ(out.state, SupervisorState::K_TURNING);
  out = d.step(reported(20.0, 20.0, TurnaroundState::DONE));  // 20 deg < 30 deg
  EXPECT_EQ(out.state, SupervisorState::COOLDOWN);
  EXPECT_TRUE(out.hold_vehicle);
  EXPECT_FALSE(out.k_turn_profile);  // profile restored on leaving
}

// Facing the route mid-turnaround: hand over on a forward leg without stopping the robot ...
TEST(DecisionKTurn, FacingTheRouteOnAForwardLegHandsOverWithoutHolding)
{
  TurnInPlaceDecision d(k_turn_params());
  into_k_turning(d, 180.0);
  auto in = reported(10.0, 20.0, TurnaroundState::ACTIVE);
  in.velocity = 0.4;
  in.speed = 0.4;
  auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::COOLDOWN);
  EXPECT_FALSE(out.hold_vehicle);
  EXPECT_FALSE(out.turnaround_active);  // the request is withdrawn
  EXPECT_FALSE(out.k_turn_profile);
  in.now = 10.2;
  out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::COOLDOWN);
  EXPECT_FALSE(out.hold_vehicle);
  in.now = 13.1;  // past cooldown_sec (3 s)
  out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::MONITOR);
}

// ... or standing still (held for the cooldown, as before) ...
TEST(DecisionKTurn, FacingTheRouteStoppedHandsOver)
{
  TurnInPlaceDecision d(k_turn_params());
  into_k_turning(d, 180.0);
  const auto out = d.step(reported(10.0, 20.0, TurnaroundState::ACTIVE));
  EXPECT_EQ(out.state, SupervisorState::COOLDOWN);
  EXPECT_TRUE(out.hold_vehicle);
}

// ... but never while backing up: stop first, then hand over.
TEST(DecisionKTurn, FacingTheRouteWhileBackingUpStopsThenHandsOver)
{
  TurnInPlaceDecision d(k_turn_params());
  into_k_turning(d, 180.0);
  auto in = reported(10.0, 10.0, TurnaroundState::ACTIVE);
  in.velocity = -0.4;
  in.speed = 0.4;
  auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::K_TURNING);
  EXPECT_TRUE(out.turnaround_active);
  EXPECT_TRUE(out.hold_vehicle);  // stopped where it is, not driven back to the start pose
  out = d.step(reported(11.0, 10.0, TurnaroundState::ACTIVE));  // now standing still
  EXPECT_EQ(out.state, SupervisorState::COOLDOWN);
  EXPECT_TRUE(out.hold_vehicle);
}

TEST(DecisionKTurn, FailedHalfTurnedTriesAgainFromThere)
{
  TurnInPlaceDecision d(k_turn_params());
  into_k_turning(d, 180.0);
  auto out = d.step(reported(10.0, 40.0, TurnaroundState::FAILED));
  EXPECT_EQ(out.state, SupervisorState::CHECK_CLEARANCE);
  out = d.step(standing(10.1, 40.0));
  EXPECT_EQ(out.state, SupervisorState::K_TURNING);
  EXPECT_EQ(out.turnaround_id, 2u);  // a new request
}

TEST(DecisionKTurn, FailedStillFacingAwayBacksUp)
{
  TurnInPlaceDecision d(k_turn_params());
  into_k_turning(d, 180.0);
  auto in = reported(10.0, 170.0, TurnaroundState::FAILED);
  in.turn_spot_found = true;
  const auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::REVERSING_TO_TURN_SPOT);
  EXPECT_TRUE(out.reverse_to_spot);
  EXPECT_FALSE(out.turnaround_active);
}

TEST(DecisionKTurn, NoAnswerFromRecoveryFallsBack)
{
  auto p = k_turn_params();
  p.enable_reverse_to_turn_spot = false;
  TurnInPlaceDecision d(p);
  into_k_turning(d, 180.0);
  auto in = standing(8.5, 180.0);  // > ack timeout + 1 s since K_TURNING, never reported
  in.k_turn_profile_ready = true;
  const auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::ERROR);
}

TEST(DecisionKTurn, AttemptsAreBounded)
{
  TurnInPlaceDecision d(k_turn_params());  // 2 attempts
  into_k_turning(d, 180.0);
  d.step(reported(10.0, 40.0, TurnaroundState::FAILED));  // -> CHECK_CLEARANCE
  auto in = standing(10.1, 40.0);
  d.step(in);  // attempt 2
  in = standing(10.2, 40.0);
  in.k_turn_profile_ready = true;
  d.step(in);
  d.step(reported(11.0, 40.0, TurnaroundState::FAILED));  // -> CHECK_CLEARANCE
  const auto out = d.step(standing(11.1, 40.0));
  EXPECT_EQ(out.state, SupervisorState::ERROR);
}

// [REVERSE-DIRECT 2026-12-23]
using autoware::turn_in_place_supervisor::DecisionOutput;
namespace
{
DecisionInput near_goal(double now, double goal_m, bool crossing)
{
  auto in = standing(now, 180.0);
  in.goal_behind_valid = true;
  in.goal_behind_m = goal_m;
  in.reverse_path_touches_crossing = crossing;
  return in;
}
DecisionOutput to_check_clearance(TurnInPlaceDecision & d, double goal_m, bool crossing)
{
  d.step(near_goal(0.0, goal_m, crossing));
  d.step(near_goal(1.0, goal_m, crossing));
  d.step(near_goal(2.0, goal_m, crossing));  // CHECK_CLEARANCE
  return d.step(near_goal(3.0, goal_m, crossing));
}
}  // namespace

TEST(DecisionReverseDirect, NearGoalWithoutCrossingBacksUpToItInBothModes)
{
  for (const auto mode : {TurnMode::SPIN, TurnMode::K_TURN}) {
    DecisionParams p = mode == TurnMode::K_TURN ? k_turn_params() : DecisionParams{};
    p.reverse_direct_max_m = 7.0;
    TurnInPlaceDecision d(p);
    const auto out = to_check_clearance(d, 5.0, false);
    EXPECT_EQ(out.state, SupervisorState::REVERSING_TO_TURN_SPOT);
    EXPECT_TRUE(out.reverse_active);
    EXPECT_FALSE(out.reverse_to_spot);
    EXPECT_FALSE(out.hold_vehicle);
  }
}

TEST(DecisionReverseDirect, NearGoalTouchingACrossingStillTurns)
{
  DecisionParams p = k_turn_params();
  p.reverse_direct_max_m = 7.0;
  TurnInPlaceDecision d(p);
  EXPECT_EQ(to_check_clearance(d, 5.0, true).state, SupervisorState::K_TURNING);
  DecisionParams q;
  q.reverse_direct_max_m = 7.0;
  TurnInPlaceDecision e(q);
  EXPECT_EQ(to_check_clearance(e, 5.0, true).state, SupervisorState::TURNING);
}

TEST(DecisionReverseDirect, FarGoalOrOffTurns)
{
  DecisionParams p = k_turn_params();
  p.reverse_direct_max_m = 7.0;
  TurnInPlaceDecision d(p);
  EXPECT_EQ(to_check_clearance(d, 7.5, false).state, SupervisorState::K_TURNING);
  DecisionParams off = k_turn_params();  // reverse_direct_max_m 0
  TurnInPlaceDecision e(off);
  EXPECT_EQ(to_check_clearance(e, 2.0, false).state, SupervisorState::K_TURNING);
  DecisionParams unknown = k_turn_params();
  unknown.reverse_direct_max_m = 7.0;
  TurnInPlaceDecision f(unknown);
  auto in = near_goal(0.0, 2.0, false);
  in.goal_behind_valid = false;  // goal not on the route ahead: no shortcut
  f.step(in);
  in.now = 1.0;
  f.step(in);
  in.now = 2.0;
  f.step(in);
  in.now = 3.0;
  EXPECT_EQ(f.step(in).state, SupervisorState::K_TURNING);
}

TEST(DecisionReverseDirect, ATurnSpotOnTheWayDoesNotStopTheBackUp)
{
  DecisionParams p;
  p.reverse_direct_max_m = 7.0;
  TurnInPlaceDecision d(p);
  ASSERT_EQ(to_check_clearance(d, 5.0, false).state, SupervisorState::REVERSING_TO_TURN_SPOT);
  auto in = near_goal(4.0, 3.0, false);
  in.speed = 0.5;
  in.turn_spot_found = true;
  const auto out = d.step(in);
  EXPECT_EQ(out.state, SupervisorState::REVERSING_TO_TURN_SPOT);
  EXPECT_FALSE(out.reverse_to_spot);
}
