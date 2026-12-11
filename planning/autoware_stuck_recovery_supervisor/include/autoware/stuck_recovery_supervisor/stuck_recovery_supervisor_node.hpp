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

#ifndef AUTOWARE__STUCK_RECOVERY_SUPERVISOR__STUCK_RECOVERY_SUPERVISOR_NODE_HPP_
#define AUTOWARE__STUCK_RECOVERY_SUPERVISOR__STUCK_RECOVERY_SUPERVISOR_NODE_HPP_

#include "autoware/stuck_recovery_supervisor/corridor_checker.hpp"
#include "autoware/stuck_recovery_supervisor/crossing_fence.hpp"
#include "autoware/stuck_recovery_supervisor/plan_switch.hpp"
#include "autoware/stuck_recovery_supervisor/mission_direction.hpp"
#include "autoware/stuck_recovery_supervisor/turn_in_place_gate.hpp"

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <autoware/route_handler/route_handler.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/msg/route_state.hpp>
#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_internal_debug_msgs/msg/int32_stamped.hpp>
#include <autoware_internal_planning_msgs/msg/planning_factor_array.hpp>
#include <autoware_internal_planning_msgs/msg/scenario.hpp>
#include <autoware_active_route_window_msgs/msg/active_route_window.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_planning_msgs/msg/path.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_stuck_recovery_msgs/msg/recovery_state.hpp>
#include <autoware_stuck_recovery_msgs/msg/stuck_diagnosis.hpp>
#include <autoware_stuck_recovery_msgs/srv/force_recovery.hpp>
#include <autoware_turn_in_place_msgs/msg/turn_in_place_supervisor_state.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_vehicle_msgs/msg/gear_report.hpp>
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int16.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <limits>
#include <map>
#include <array>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace autoware::stuck_recovery_supervisor
{

// ---------------------------------------------------------------------------
// FSM state.
//
// Values are stable -- do NOT renumber.  They are mirrored in RecoveryState.msg,
// plotted straight out of bags, and shown in the RViz overlay.
//
//   NOMINAL  = 0   nothing to see here
//   SUSPECT  = 1   ego is stopped for no legitimate reason; timer running
//   PROBE    = 2   costmap armed; measuring the lateral corridor
//   RECOVERY = 3   recovery scenario active; freespace is driving
//   BLOCKED  = 4   corridor too narrow -- stay stopped, raise diagnostics
//   COOLDOWN = 5   episode over (handed back or given up); pause, then start afresh
//   ABORT    = 6   retired -- never entered; giving up is a COOLDOWN
// ---------------------------------------------------------------------------
enum class State : int32_t {
  NOMINAL = 0,
  SUSPECT = 1,
  PROBE = 2,
  RECOVERY = 3,
  BLOCKED = 4,
  COOLDOWN = 5,
  // 6 was ABORT, a latched failure with its own shadow replanning and retry rules.  Giving up
  // now goes straight to COOLDOWN (see abort_episode()), and this value is never entered.
  // Kept, like 7, so bags recorded before the removal still decode.
  ABORT = 6,
  // 7 was BACKOFF, a blind retreat along the path the robot came from.  It is gone:
  // it drove the robot backwards against its own mission direction for as long as the
  // obstacle kept coming, and that is the behaviour this feature must not have.  The
  // number stays reserved so bags recorded before the removal still decode.
  // The robot stopped past the live part of freespace's plan, so the nearest point to
  // it already has zero velocity.  Nothing restarts on its own from there: the smoother
  // reads target_vel = 0, and freespace does not consider a replan necessary because
  // the robot is still close to the trajectory (well inside th_course_out_distance_m).
  // Re-publishing the route forces freespace to reset and plan afresh from where the
  // robot actually is.
  REPLAN = 8,
  // Every road back to lane driving runs through here.  Recovery used to hand over the
  // moment the corridor read clear and the robot was near the path -- and near the path is
  // not the same as pointing along it.  Measured on the robot: handed back at 0.067 m of
  // lateral error, comfortably inside tolerance, but 57 degrees of heading error; lane
  // driving then accelerated and the robot was 1.41 m off the path two seconds later.
  // TRANSIT drives the reference path itself, at the recovery crawl, until the robot is
  // actually pointing the way the path goes.
  TRANSIT = 9,
};

/// How far the supervisor is allowed to go.  Set from the `mode` parameter so the
/// rollout stages can be selected from a launch argument without a rebuild.
enum class Mode : uint8_t {
  DETECT_ONLY = 0,  // observe and publish only; never acts
  PROBE_ONLY = 1,   // additionally arms the costmap and measures the corridor
  RECOVERY = 2,     // full behaviour
};

class StuckRecoverySupervisorNode : public rclcpp::Node
{
public:
  explicit StuckRecoverySupervisorNode(const rclcpp::NodeOptions & options);

private:
  // ------------------------------------------------------------------
  // Parameters (loaded once in the constructor, then clamped)
  // ------------------------------------------------------------------
  struct Param
  {
    double update_rate_hz{10.0};
    std::string mode{"detect_only"};

    // detection
    double th_stopped_velocity_mps{0.05};
    double unstuck_progress_m{0.5};
    double suspect_timeout_sec{12.0};
    double goal_reached_dist_m{1.0};
    double map_stop_patience_sec{90.0};
    // A STOP planning factor only counts as a blockage if its control point is this
    // close.  Without it, a robot stopped for some other reason while an obstacle_stop
    // factor sits 20 m ahead would be misclassified as blocked and eventually recover
    // for no reason.  Being stopped already implies we are at the stop point, so this
    // only has to reject the far-away case.
    double th_stop_factor_distance_m{3.0};
    double th_commanded_velocity_mps{0.15};
    double mechanical_confirm_sec{2.0};

    // probe / corridor
    double probe_warmup_sec{1.0};
    double probe_step_m{0.25};
    double lateral_margin_m{0.15};
    double max_scan_half_width_m{4.0};
    int occupancy_threshold{50};

    // recovery
    // How far ahead the corridor question is asked (PROBE and the RECOVERY exit test).
    double corridor_scan_distance_m{8.0};
    // Goal-candidate search: start here, step by this interval, give up at this range.
    // Floor for the goal search.  The search normally starts from the obstacle instead
    // (see goal_offset_beyond_obstacle_m); this is only the minimum.
    double min_long_distance_to_check{3.0};
    // How far PAST the nearest blockage the first goal candidate is placed.  Shooting a
    // fixed distance from the robot could put the first goal on the near side of the
    // obstacle, where freespace has no reason to go around it at all.
    double goal_offset_beyond_obstacle_m{2.0};
    double goal_check_interval_m{1.0};
    // A goal is only placed where the path has already been clear for this long.  A
    // single free footprint is not enough: it can sit wedged a handful of centimetres
    // past the obstacle, which is where the robot was being sent.
    double goal_min_clear_length_m{2.0};
    double max_goal_search_distance_m{30.0};
    // Mirror of vehicle_shape_margin_m in the recovery freespace profile.  The escape
    // goal is validated against the same inflated footprint freespace will use, so we
    // never hand it a goal it is going to reject outright.
    double goal_shape_margin_m{0.2};
    // Mirror of escape.vehicle_shape_margin_m in the recovery freespace profile, in the same
    // convention freespace uses: added to the vehicle's length and width, i.e. half of it on
    // each side.  Freespace can plan out of a start whose footprint is clear at THIS margin,
    // so this, not goal_shape_margin_m, decides whether the start is hopeless.
    double escape_shape_margin_m{0.05};
    double recovery_timeout_sec{60.0};
    double clear_hold_sec{1.0};
    /// How far ahead handback_clearance_ok() looks, along both the driven plan and the
    /// centerline.  It is not corridor_scan_distance_m: that one asks where the blockage
    /// is, this one asks whether lane driving would stop again once it had the robot.
    double handback_horizon_m{6.0};
    /// Fallback for a preset that does not set handback_margin_m of its own.
    double handback_margin_m{0.26};
    // Recovery may only hand back once the robot has REJOINED the path.  Judging the exit
    // purely on "the corridor ahead is clear" let it hand back while still standing beside
    // the obstacle: the robot's projection onto the path had already advanced past the
    // blockage, so the sweep looked clear, while lane driving -- which drives the path
    // itself -- still saw the obstacle and stopped again.  That disagreement is what made
    // the state flip between Recovery and LaneDriving indefinitely.
    double rejoin_lateral_tolerance_m{0.5};

    // TRANSIT: the handover state.  Exit is on HEADING, because heading is what the old
    // lateral-only gate missed.
    double transit_yaw_tolerance_rad{0.26};  // 15 deg
    // Held continuously, so a robot swinging through alignment does not hand back mid-swing.
    double transit_hold_sec{1.0};
    // If it cannot line up in this long it is not going to; stop rather than crawl forever.
    double transit_timeout_sec{30.0};
    /// The brake holding TRANSIT this long sends the robot back to RECOVERY, where freespace
    /// can plan around what it is holding against.
    double transit_aeb_exit_sec{3.0};
    /// After such a fall-back, RECOVERY may enter TRANSIT again only once the robot has moved
    /// this far from where TRANSIT was braked.
    double transit_retry_progress_m{0.5};
    // How much of the reference path TRANSIT actually drives.  It only has to converge onto
    // the path, not travel it: the reference path is the lane, and the lane runs straight
    // through the obstacle recovery just went around.  Driving 30 m of it meant the
    // drivable-area test saw that obstacle 7 m ahead, refused the whole thing, and held the
    // robot at zero until the state timed out.
    double transit_lookahead_m{5.0};
    /// Shortest join segment the transit plan may use to bring the robot from where it
    /// actually stands onto the reference path.  A longer join is gentler; this is the
    /// floor, and the join grows with how far off the robot is.
    double transit_join_min_m{1.5};
    /// Join length per metre of lateral offset.  2.5 gives roughly a 22-degree approach.
    double transit_join_gain{2.5};

    // Recovery's own emergency brake.  The relayed plan was computed against an older
    // costmap; if the world has since put something in it, stop rather than drive it.
    double aeb_lookahead_m{1.5};
    double aeb_margin_m{0.05};
    // Ignore anything this close: the robot is already there, and the planner accepted
    // that clearance when it produced the plan.  Without this the brake latches on the
    // inflation around the robot and it can never move at all.
    double aeb_skip_ahead_m{0.3};
    // How far the robot may be from the plan it is following before the plan stops
    // describing where it is going and the brake goes on.
    double aeb_max_deviation_m{0.6};
    // Occupancy value at which the BRAKE considers a cell solid.  Must match the
    // recovery freespace planner's obstacle_threshold: braking on cells the planner
    // ignores means overruling a plan it just validated on the same grid, which is a
    // deadlock, not a safety net.  Also used by the drivable-area test.
    int aeb_occupancy_threshold{100};
    // A brake that has been on this long is not protecting against a passing hazard --
    // the plan is no longer drivable, so replan instead of holding until the episode
    // times out.  That deadlock is exactly what a whole 60 s episode was lost to.
    double aeb_hold_replan_sec{3.0};
    // How much of a plan may start on ground the costmap calls blocked before the plan is
    // refused.  Recovery is often called precisely because the robot has ended up half off
    // the road, so its own footprint reads blocked and so do the first metre or so of any
    // plan that digs it out.  Judging those points would refuse every possible plan --
    // which is what happened: ten goal candidates in a row were all rejected at the same
    // point, the robot's own position.  Past this distance the plan has had its chance to
    // reach clear ground, and anything still blocked is a plan going somewhere it must not.
    double containment_grace_m{2.0};
    // Draw, in rviz, the very footprint boxes these checks evaluate.  Cheap, and it turns
    // "why did it brake, the obstacle was far away" from an argument into something you
    // can look at -- the answer that time was that the box under the robot itself was on
    // blocked ground, which no amount of staring at the obstacle would have revealed.
    bool publish_footprint_markers{true};

    // Where the reference path comes from.
    //
    // "centerline" rebuilds it from the lanelet map through the route handler, so it
    // carries the prefer_lateral_ratio bias and is recomputed rather than inherited.
    // "trajectory" freezes whatever lane driving last published, which means recovery
    // reasons about a path that already has an avoidance shift baked into it -- the very
    // shift that was being driven when the robot got stuck.
    std::string reference_path_source{"centerline"};
    std::string topic_map{"/map/vector_map"};
    double max_lateral_excursion_m{2.0};
    // Sanity check on the recovery grid, not a precise measurement.  costmap_generator
    // paints the whole window occupied and carves the road lanelets out of it, so a real
    // grid is mostly wall -- 60% occupied when measured on the robot.  A map with no
    // subtype=road lanelets makes it return early and leave the layer free everywhere,
    // silently, and then "stay on the road" guarantees nothing.  Anything below this is
    // taken as that failure rather than as a very open road.
    double min_occupied_fraction{0.05};

    // Hard speed ceiling for everything this scenario drives.  Applied in the relay
    // because the supervisor is the single publisher there, so it cannot be bypassed;
    // the external velocity-limit channel is no good for this since it can only ever
    // lower a limit, and measurements showed the trajectory reaching control at anything
    // from 0.250 to 0.303 m/s.
    double recovery_speed_limit_mps{0.278};
    // Measured speed above this multiple of the limit commands a stop until the speed is back
    // under the limit.  See the overspeed governor in relay_recovery_trajectory().
    double recovery_overspeed_ratio{1.5};
    // Must stay above the smoother's stop_dist_to_prohibit_engage (0.2 m).  Purely for
    // the warning below -- it explains a robot that refuses to move for no visible
    // reason, which is otherwise a very expensive thing to work out.
    /// Shortest distance to the plan's next stop point that the longitudinal controller
    /// will still engage on.  Must be >= the controller's own DRIVE entry distance
    /// (pid.param.yaml: drive_state_stop_dist 0.5 + drive_state_offset_stop_dist 1.0
    /// = 1.5 m).  Setting it below that opens a dead band where the controller refuses
    /// to move but this node still calls the plan drivable, so nothing replans and the
    /// episode runs out its timeout with the robot standing still.
    double min_engageable_stop_distance_m{1.5};

    // Legs against the mission, planned by freespace.
    //
    // BACKOFF was a blind retreat: the supervisor drove the robot back along the path it
    // came from, with no plan, for as long as the obstacle kept coming.  What is allowed
    // here is different in kind: a leg against the mission is only ever driven as PART of
    // a freespace plan that the supervisor has seen whole -- every cusp of it -- and that
    // ends travelling the way the mission goes.  A three-point turn, not a retreat.
    //
    // false restores the strict rule: every segment must travel with the mission.
    bool allow_counter_mission_legs{true};
    /// Most direction changes one plan may have.  2 is forward-back-forward.
    int max_direction_changes{2};
    /// Shortest leg a plan with cusps may have.  Every leg ends at a stop, and the robot
    /// has to be able to set off again for the next one.  Defaults to the engage distance.
    double min_leg_length_m{1.5};
    /// Total length of the legs against the mission in one plan.
    double max_counter_mission_per_plan_m{3.0};
    /// How far back along the reference path, from the furthest point it has reached this
    /// episode, the robot may be put by the plans it drives.  Measured along the PATH, so
    /// ground won back by driving on pays it off, and a new plan is only accepted if its
    /// legs against the mission fit in what is left.  This is the bound on "the obstacle
    /// closes in and the robot keeps giving ground".
    double max_ground_given_m{4.0};
    // How long to wait for a usable plan before moving on to the next goal candidate.
    double goal_retry_sec{4.0};
    // The plan must look spent for THIS long, continuously, before it stops counting as a
    // usable plan for the goal-retry timer.  A single short segment is not evidence of
    // anything.
    double spent_hold_sec{2.0};
    // A freespace plan is only trusted if it arrived AFTER this episode's route was
    // published, and recently.  Both matter: /planning/recovery/route is transient_local
    // (it has to be -- freespace subscribes latched), so a goal from a previous episode
    // survives on the topic and freespace can answer it the moment it is re-armed.
    // Relaying that answer once sent the robot to a previous scenario's goal.
    double freespace_plan_timeout_sec{1.0};
    // The recovery costmap must be FRESH.  Holding on to the last grid received meant
    // that when the recovery container died the supervisor carried on sweeping a frozen
    // snapshot -- reporting an unchanging clear corridor and exiting recovery instantly,
    // with nothing to indicate the planner was gone.
    double costmap_timeout_sec{1.0};

    // --- continuous execution (freespace is a planner server, this node the executor) ---
    // Segment execution, moved here from freespace: stopped this long, within this distance
    // of the cusp, moves on to the next segment -- unless it stopped further than the
    // tolerance from the cusp, in which case the rest of the plan is dropped and the next
    // fresh plan, made from where the robot actually stands, takes over.
    double cusp_arrived_distance_m{0.5};
    double cusp_stopped_sec{1.0};
    double replan_at_cusp_tolerance_m{0.15};
    // Plan optimizer.  Cost of a plan = obstruction inside the internal AEB's window, each
    // pose weighted w(s) = clamp(reference_distance / s, 1, max_weight) by its distance s
    // along the plan, integrated over arc; plus stop_penalty when adopting it means stopping
    // to change direction now.  A new plan is adopted when its cost is within tie_epsilon of
    // the current one's or lower -- ties go to the newest plan.
    double optimizer_reference_distance_m{1.0};
    double optimizer_max_weight{5.0};
    double optimizer_stop_penalty{0.5};
    double optimizer_tie_epsilon{0.01};
    // [PLAN-HOLD 2026-12-08] When a clear plan in hand may be replaced (plan_switch.hpp);
    // tie_epsilon is copied in.
    plan_switch::Params plan_hold{};
    // Internal AEB hysteresis: blocked this long before braking, clear this long before
    // releasing.  A stale costmap still brakes at once.
    double aeb_onset_sec{0.2};
    double aeb_release_sec{0.5};
    // Escape-goal selection: "first_fit" (first point with goal_min_clear_length_m of clear
    // path behind it) or "top_large_fit" (every such point up to the edge of the costmap,
    // ranked by lateral clearance, searched up to goal_clearance_cap_m).
    std::string goal_selection{"top_large_fit"};
    double goal_clearance_cap_m{1.0};
    // The escape goal is re-selected throughout RECOVERY, from where the robot is and the
    // costmap as it is now, every goal_reselect_period_sec -- and at once if the goal itself
    // becomes blocked.  It only moves when the new winner is clearly better: at least
    // goal_reselect_min_gain_m more clearance (top_large_fit), or at least
    // goal_reselect_min_shift_m away (first_fit).  Otherwise two near-equal spots would trade
    // places every period and the plan with them.
    double goal_reselect_period_sec{1.0};
    double goal_reselect_min_gain_m{0.05};
    double goal_reselect_min_shift_m{0.5};

    // budget
    int max_attempts{2};
    /// Pause after an episode ends -- handed back, or given up -- before the watchdog may
    /// open the next one.  Giving up has no state of its own any more: it is a cooldown.
    double cooldown_sec{1.0};
    /// How long BLOCKED waits before re-measuring the corridor.
    double blocked_retry_sec{60.0};
    double max_episode_duration_sec{180.0};
    /// [UNKNOWN-STOP 2026-09-16] How long the corridor must read clear, while SUSPECT is
    /// holding an unexplained stop, before the watchdog releases back to lane driving.
    double unknown_stop_clear_hold_sec{3.0};
    /// How many times in a row SUSPECT may release an unexplained-but-clear stop before it
    /// stops re-arming and holds.  The budget resets the moment the robot is seen moving,
    /// so it only ever bounds a robot that is getting nowhere.
    int max_unknown_releases{3};

    // classification inputs
    std::vector<std::string> pathological_factor_topics{};
    std::vector<std::string> legit_factor_topics{};
    // Legit factor topics whose STOP never runs out of map_stop_patience_sec: a module that
    // waits for traffic on purpose (road_crossing, common_crossing) may hold for minutes.
    std::vector<std::string> unbounded_legit_factor_topics{};

    // [CROSSING-FENCE 2026-12-08] Recovery / TRANSIT never carry the robot into a
    // pre_road_crossing / pre_common_crossing lanelet ahead (nor from a pre onto its
    // crossing): the plan is cut before it, and the robot standing there is handed back to
    // lane driving, whose crossing modules decide the rest.  See crossing_fence.hpp.
    bool crossing_fence_enable{true};
    double crossing_fence_lookahead_m{80.0};       // route length searched for a fence
    double crossing_fence_handback_dist_m{1.0};    // stopped this close to the cut: hand back
    double crossing_fence_latch_release_dist_m{40.0};  // or travelled this far: latch off

    // [RECOVERY-ALWAYS 2026-12-10] mode "always": recovery drives the whole mission.
    // The reference path is lane driving's own path (behavior_path + behavior_velocity: the
    // avoidance shift and the map modules' stop points), refreshed every tick, and the escape
    // goal rolls along it always_goal_ahead_m in front of the robot.
    std::string topic_behavior_path;
    std::string topic_objects{"/perception/object_recognition/objects"};
    double always_goal_ahead_m{8.0};          // where the rolling goal is placed [m]
    double always_goal_min_ahead_m{3.0};      // never closer than this, when searching for a free pose
    double always_goal_replace_within_m{5.5}; // re-place the goal once it is this close [m]
    double always_speed_limit_mps{1.39};      // cruise speed of the recovery plan [m/s]
    bool always_use_reference_velocity{true}; // cap the plan by the path's velocities (stop points)
    double always_preset_reselect_sec{1.0};   // how often the lanelet's preset is looked up again
    double always_behavior_path_timeout_sec{1.0};  // older than this: fall back to the centerline
    // Follow the reference path itself while it is clear and the robot is on it; freespace (A*)
    // only when it is not.  A* plans are arcs at the minimum turning radius joined by straights,
    // which the velocity smoother's lateral-acceleration limit holds to ~0.95 m/s.
    bool always_reference_follow{true};
    double always_frenet_max_offset_m{1.2};     // widest shift either side [m]
    double always_frenet_offset_step_m{0.1};
    std::vector<double> always_frenet_lengths_m{1.5, 2.5, 4.0, 6.0};  // transition lengths [m]
    double always_frenet_max_curvature{1.2};    // steering cap (min radius 0.6 m) [1/m]
    double always_frenet_max_lateral_accel{0.5};
    double always_frenet_boxed_speed_mps{0.1};  // slower than this with no way through = boxed in
    double always_frenet_commit_dist_m{8.0};
    double always_frenet_disable_tag_ramp_m{3.0};  // disable_frenet: back to d = 0 over this [m]
    double always_frenet_crossing_max_lookahead_m{60.0};  // pre/road_crossing: horizon cap [m]
    double always_frenet_w_side_flip{3.0};     // extra cost for the side opposite the committed one
    double always_frenet_switch_margin{0.3};   // a new shift must be this much cheaper
    double always_frenet_wall_margin_m{0.0};    // clearance to the lanelet walls for a shift [m]
    std::vector<std::string> always_keep_preset_speed{"crossing"};  // presets keeping their speed
    double always_goal_hold_dist_m{1.0};        // stopped this close to the goal: hold [m]
    double always_goal_final_m{3.0};            // path this short to the goal: final approach [m]  // kappa v^2 limit [m/s^2]
    double always_frenet_resume_free_m{2.0};    // back from A* with this much room to follow [m]
    double always_frenet_max_heading_rad{0.6};  // robot heading vs path, else A*
    double always_frenet_margin_m{0.2};         // footprint clearance when choosing [m]
    double always_frenet_stop_gap_m{0.5};       // stop this far short of first contact [m]
    double always_frenet_stop_decel{0.8};       // velocity profile into that stop [m/s^2]
    double always_frenet_astar_after_sec{4.0};  // boxed in this long: hand to A*
    double always_frenet_aeb_astar_after_sec{3.0};  // brake held the frenet path this long: A*
    double always_frenet_aeb_resume_moved_m{1.5};   // ...and no frenet again before moving this far
    double always_frenet_aeb_resume_after_sec{20.0};  // ...or this long has passed
    double always_frenet_w_offset{1.0};
    double always_frenet_w_change{0.5};
    double always_frenet_w_length{1.0};
    double always_reference_clear_hold_sec{0.5};  // clear this long before going back to the path
    double always_reference_lookahead_m{15.0};    // length of the trajectory built on the path [m]

    // topics
    std::string topic_odometry;
    std::string topic_velocity_status;
    std::string topic_control_cmd;
    std::string topic_trajectory;
    std::string topic_route;
    std::string topic_route_state;
    std::string topic_operation_mode;
    std::string topic_control_mode;
    std::string topic_gear;
    std::string topic_scenario;
    std::string topic_occupancy_grid;
    /// The same costmap with the drivable-area walls left out: obstacles only.
    std::string topic_points_occupancy_grid;
    std::string topic_recovery_trajectory;
    std::string topic_freespace_full_trajectory;
    std::string topic_recovery_is_completed;
    std::string topic_road_crossing_state;
    std::string topic_emergency_code;
    std::string topic_robot_fsm;
    // [TURN-IN-PLACE 2026-11-05] The turn-in-place supervisor's state.
    std::string topic_turn_in_place_state;
    std::string topic_out_scenario;
    std::string topic_out_route;
    std::string topic_out_force_recovery;
    std::string topic_out_state;
    std::string topic_out_state_int;
    std::string topic_out_diagnosis;
    std::string topic_out_markers;
    std::string topic_out_escape_goal;
    std::string topic_out_recovery_trajectory;
    std::string service_force_recovery;

    std::vector<int64_t> road_crossing_hold_states{};

    // [TURN-IN-PLACE 2026-11-05]
    /// "auto" (infer reverse missions from the geometry) or "forward_only" (robot v2: the
    /// mission is always driven nose-first).  See mission_direction.hpp.
    std::string mission_direction{"auto"};
    /// While the turn-in-place supervisor is holding / turning the robot, its stop is
    /// legitimate here.  Inert until the first state message arrives.
    bool respect_turn_in_place{true};
    /// A holding state older than this no longer gates (its publisher is gone).
    double turn_in_place_state_timeout_sec{2.0};
  };

  // ------------------------------------------------------------------
  // Lifecycle
  // ------------------------------------------------------------------
  void load_parameters();
  void setup_interfaces();
  void on_timer();

  // FSM steps
  void step_nominal();
  void step_suspect();
  void step_probe();
  void step_recovery();
  // [RECOVERY-ALWAYS 2026-12-10]
  void step_always();
  void enter_always(const std::string & why);
  bool may_drive_always() const;
  bool refresh_reference_from_behavior_path();
  void place_rolling_goal();
  void reselect_preset_while_driving();
  void apply_reference_velocity_cap(autoware_planning_msgs::msg::Trajectory & traj) const;
  double speed_limit() const;
  void step_blocked();
  void step_cooldown();
  /// Give up on this episode: record why, and go to COOLDOWN so the next one starts fresh.
  void abort_episode(const std::string & why);
  /// SUSPECT -> RECOVERY in recovery mode, PROBE bypassed.  The first escape goal is chosen by
  /// reselect_escape_goal() once the recovery costmap is up.
  void enter_recovery(const std::string & why);
  /// Drive the reference path at the recovery crawl until the robot points along it.
  void step_transit();
  /// False while the robot has not yet moved transit_retry_progress_m since TRANSIT last fell
  /// back to RECOVERY.
  bool may_enter_transit();
  /// Trajectory along the reference path from the robot, at recovery_speed_limit_mps,
  /// signed by the mission's direction of travel.
  autoware_planning_msgs::msg::Trajectory build_transit_trajectory(double lookahead_m = -1.0) const;
  /// Signed heading error between the robot and the reference path's direction of travel.
  std::optional<double> heading_error_to_reference() const;
  /// True when the robot is stopped and there is no usable velocity left ahead of it in
  /// the plan being relayed -- i.e. the plan is spent and only a replan can help.
  /// \param stop_dist_out when non-null, receives the distance from the robot to the
  ///        plan's next stop point.  Only meaningful when one was found; left untouched
  ///        otherwise.  This function is const, so it cannot log through the node clock
  ///        -- the caller does that instead.
  bool plan_is_spent(double * stop_dist_out = nullptr) const;
  /// plan_is_spent() held continuously for spent_hold_sec, and long enough after entering
  /// the state that the robot had a fair chance to drive.
  bool plan_is_spent_confirmed();
  /// Take the newest freespace plan, if there is one not yet looked at, and adopt it when
  /// it is acceptable and costs no more than the plan being driven.
  void consider_candidate_plan();
  /// Advance the adopted plan's segment at a cusp, and publish the current segment into
  /// freespace_trajectory_ for everything downstream to use.
  void update_adopted_segment();
  void adopt_plan(const autoware_planning_msgs::msg::Trajectory & plan, const std::string & why);
  void drop_adopted_plan();
  /// The internal AEB's window over `traj`: from the pose nearest the robot to
  /// aeb_lookahead_m, counting only obstruction beyond what the robot already stands on.  Returns the weighted, arc-integrated obstruction.  When
  /// `first_blocked_out` is non-null it receives the first pose the brake would stop for.
  /// `lookahead_m` < 0 means the brake's window (aeb_lookahead_m); the plan-hold check passes
  /// the whole remaining plan.
  double plan_obstruction(
    const autoware_planning_msgs::msg::Trajectory & traj,
    std::optional<std::pair<double, geometry_msgs::msg::Pose>> * first_blocked_out,
    double lookahead_m = -1.0) const;
  /// [PLAN-HOLD] What plan_switch::decide() needs about the plan in hand and `candidate`.
  plan_switch::Situation plan_switch_situation(
    const autoware_planning_msgs::msg::Trajectory & candidate, double cost_new,
    double cost_now) const;
  /// {blocked, total} footprint samples (with margin) on cells at or above threshold, or
  /// off-grid.
  std::pair<size_t, size_t> footprint_blocked_count(
    const geometry_msgs::msg::Pose & pose, double margin, int threshold) const;
  /// footprint_blocked_count() against an explicit grid.  `off_grid_blocks` decides what a
  /// sample outside the grid counts as: true for the combined costmap, where leaving the
  /// known world is itself a reason to stop, false for the obstacle-only grid, where it
  /// only means nothing has been seen there.
  std::pair<size_t, size_t> footprint_blocked_count_in(
    const nav_msgs::msg::OccupancyGrid & grid, const geometry_msgs::msg::Pose & pose,
    double margin, int threshold, bool off_grid_blocks) const;
  /// Is every obstacle far enough from the robot that lane driving will not stop the
  /// moment it is handed back?  Walks the plan the robot is driving AND the lane
  /// centerline, out to handback_horizon_m, with the footprint grown by the preset's
  /// handback_margin_m, against the obstacle-only grid.  When `first_violation_out` is
  /// non-null it receives the arc and pose of the first offending sample.
  /// Not const: it throttles its own diagnostics, which needs the node clock.
  bool handback_clearance_ok(
    std::optional<std::pair<double, geometry_msgs::msg::Pose>> * first_violation_out);
  bool points_grid_is_fresh() const;
  /// Optimizer cost of driving `plan` from where the robot is now.
  double plan_cost(const autoware_planning_msgs::msg::Trajectory & plan, bool * needs_flip);
  /// recovery_path_is_blocked() through the onset/release hysteresis.  True = brake.
  bool aeb_brake(const autoware_planning_msgs::msg::Trajectory & traj);
  /// Largest extra margin, up to goal_clearance_cap_m, at which the goal footprint is free.
  double goal_clearance(const geometry_msgs::msg::Pose & pose) const;
  void transition(State next, const std::string & reason);

  // Detection helpers
  void update_motion();
  void classify_stop();
  bool is_operational() const;
  bool is_stuck_candidate() const;
  /// [TURN-IN-PLACE 2026-11-05] Re-evaluate the turn-in-place gate for this tick and log
  /// when its verdict changes.  Sets turn_in_place_holding_.
  void update_turn_in_place_gate();
  /// Id of a lanelet tagged `disable_recovery=true` that contains the robot, if any.  Such a
  /// lanelet is one the map author does not want recovery manoeuvring in at all.
  std::optional<lanelet::Id> recovery_disabled_lanelet() const;

  // [CROSSING-FENCE 2026-12-08]
  /// Base_link and both bumpers at `pose` (the points disable_recovery is judged on).
  std::array<lanelet::BasicPoint2d, 3> footprint_points(const geometry_msgs::msg::Pose & pose) const;
  /// Choose this episode's fence from the route ahead (on entering RECOVERY).
  void arm_crossing_fence();
  /// Id of the fence lanelet the footprint at `pose` touches, if any.
  std::optional<lanelet::Id> fence_touched(const geometry_msgs::msg::Pose & pose) const;
  /// Cut a RECOVERY / TRANSIT trajectory before its first point touching the fence.
  void apply_crossing_fence(autoware_planning_msgs::msg::Trajectory & traj);
  /// Robot stopped at the fence: hand back to lane driving and latch.  True if it did.
  bool crossing_fence_handback();
  /// Release the latch once lane driving has the robot on the crossing, or far past it.
  void update_crossing_fence_latch();

  // Recovery helpers
  bool capture_reference_path();
  /// Reference path from the lanelet centerline, biased by prefer_lateral_ratio.  Returns
  /// false when the map or route are not available yet, so the caller can fall back.
  bool capture_reference_path_from_centerline();
  /// The route lanelet ego is on, picked to run the way lane driving is taking ego where route
  /// lanelets overlap (an out-and-back route: the outbound and return legs both lie under ego).
  bool find_ego_route_lanelet(lanelet::ConstLanelet * lanelet);
  /// Set the active route window (autoware_active_route_window) on route_handler_ and return the
  /// lanelet ego is on by it; false, with the full route in use, without a fresh valid window.
  bool apply_active_route_window(lanelet::ConstLanelet * ego_lanelet);
  /// Reference path copied from the last lane-driving trajectory.  The original behaviour,
  /// kept as the fallback for when the map is not up yet.
  bool capture_reference_path_from_trajectory();
  std::optional<geometry_msgs::msg::Pose> compute_escape_goal() const;
  CorridorResult sweep(size_t from_index) const;
  /// Sweep an arbitrary path rather than reference_path_.  The lateral mirroring is
  /// derived from THAT path's own heading against ego, not from the reference path's.
  CorridorResult sweep_path(
    const std::vector<geometry_msgs::msg::Pose> & path, size_t from_index) const;
  /// The trajectory lane driving is currently asking the robot to follow, as poses, from
  /// the point nearest ego onward.  Empty when there is no usable trajectory.
  std::vector<geometry_msgs::msg::Pose> followed_path() const;
  /// Is the recovery costmap present AND recent?  A stale grid is worse than none.
  bool costmap_is_fresh() const;
  /// True on a reversed route, where the path yaw is the travel direction and the
  /// robot faces the other way -- so lateral left/right has to be mirrored.
  bool path_yaw_opposes_ego() const;
  /// [TURN-IN-PLACE 2026-11-05] The MOTION decision: is the mission driven backwards along
  /// the route?  path_yaw_opposes_ego() unless mission_direction pins it to forward.  Every
  /// "which way does the mission drive / which heading will the robot arrive with" question
  /// goes through here; geometric left/right mirroring keeps asking path_yaw_opposes_ego().
  bool mission_is_reverse() const;
  /// Is the inflated vehicle footprint at `pose` clear of the recovery grid?  Off-grid
  /// counts as blocked, which also keeps the goal inside the costmap window.
  bool footprint_is_free(const geometry_msgs::msg::Pose & pose) const;
  /// Same test with a chosen margin, so the emergency brake can be stricter about what
  /// counts as a collision than the goal search is about where it may aim.
  bool footprint_is_free_with_margin(
    const geometry_msgs::msg::Pose & pose, double margin, int threshold) const;
  /// Lateral distance from the robot to the reference path; the measure of "has rejoined".
  double lateral_offset_from_path() const;
  /// Is `goal` still ahead of the robot ALONG THE PATH?  Measured by arc position, not by
  /// the vehicle heading: on a reversed route the goal is legitimately behind the nose.
  bool goal_is_ahead(const geometry_msgs::msg::Pose & goal) const;
  /// Advance goal_index_ past any candidate the robot has already passed.  Returns false
  /// when none are left ahead.
  bool advance_past_passed_goals();
  /// True when the robot is close enough to the reference path that lane driving, which
  /// drives that path, can take it back.  Every hand-back has to pass this.
  bool rejoined_reference_path() const;
  /// Farther from the reference path than max_lateral_excursion_m.  Checked by RECOVERY to
  /// abort, and by ABORT before it lets a shadow plan take the robot back.
  bool excursion_exceeded() const;
  /// Would following this plan drive into something the costmap now shows?
  bool recovery_path_is_blocked(const autoware_planning_msgs::msg::Trajectory & traj);
  /// Direction the MISSION travels in, in the robot's own frame: +1 when the robot drives
  /// nose-first (forward motion mode), -1 when it drives backwards along the route
  /// (reverse motion mode).  One definition, used everywhere, so both motion modes go
  /// through identical code.  [TURN-IN-PLACE 2026-11-05] Always +1 with
  /// mission_direction=forward_only.
  double mission_travel_sign() const;
  /// Does this plan move the robot the way the mission is going, all of it?  The strict
  /// rule: used for TRANSIT, and for freespace segments when allow_counter_mission_legs is
  /// off or the whole plan is not available to judge them by.
  bool plan_follows_mission_direction(const autoware_planning_msgs::msg::Trajectory & traj);
  /// Judge a whole freespace plan: how many times it changes direction, how much of it runs
  /// against the mission, whether that fits in the ground budget, and whether it ends going
  /// the mission's way.  Judged once per plan (cached by stamp).  Sets aeb_reason_ when it
  /// refuses.
  bool full_plan_is_acceptable(const autoware_planning_msgs::msg::Trajectory & full);
  /// Arc position of `pose` along reference_path_, increasing in the mission's direction.
  std::optional<double> arc_position_on_reference(const geometry_msgs::msg::Pose & pose) const;
  /// Every pose of the plan, footprint and all, inside the drivable area of the recovery
  /// costmap.  Outside the road lanelets is occupied there, so this is also the guarantee
  /// that recovery never steers the robot off the road.
  /// \param first_bad_index_out when non-null and the plan is refused, receives the index
  ///        of the first point whose footprint is not free.  Every earlier point has
  ///        already passed the same test, so the plan is safe up to there.
  bool plan_stays_inside_road(
    const autoware_planning_msgs::msg::Trajectory & traj,
    size_t * first_bad_index_out = nullptr);
  /// Give up on the current escape goal and take the next one still ahead; ABORT when the
  /// list is exhausted.  This is what replaced the retreat.
  void reject_plan_and_try_next_goal(const std::string & why);
  /// Is the pose inside the recovery costmap window at all?  Used only to explain, in
  /// the log, why candidates were skipped.
  bool pose_is_on_grid(const geometry_msgs::msg::Pose & pose) const;
  /// Is the whole vehicle footprint at this pose still inside the costmap window?  Off the
  /// window is "cannot see", which is a different thing from "not drivable" and must not be
  /// judged as if it were.
  bool footprint_within_grid(const geometry_msgs::msg::Pose & pose) const;
  void publish_recovery_arming(bool active);
  void publish_recovery_route(const geometry_msgs::msg::Pose & goal);
  /// Ordered escape-goal candidates, nearest usable first.
  /// \param verbose log the search summary.  Off for the periodic re-selection, which would
  ///        otherwise repeat it every period.
  std::vector<geometry_msgs::msg::Pose> collect_goal_candidates(bool verbose = true) const;
  /// Re-run the goal search during RECOVERY and move the goal when the result is clearly
  /// better, or when the current goal has become blocked.
  void reselect_escape_goal();
  bool publish_current_goal();
  /// Forget every trace of the recovery scenario: the held plan, the goal, the candidate
  /// list and the relayed trajectory.  Called whenever the scenario is left or a new
  /// route is published, so nothing from one episode can act in another.
  void discard_recovery_state();
  void relay_recovery_trajectory();
  /// Zero-velocity trajectory at the robot, for when this scenario owns the trajectory but has
  /// no plan to relay.
  void publish_hold_trajectory();
  /// Hard-limit every point's speed magnitude, keeping its sign.
  void clamp_recovery_speed(autoware_planning_msgs::msg::Trajectory & traj) const;


  // Output
  void publish_outputs();
  void publish_markers();
  /// Verdict for one footprint box, in the order the checks apply them.
  /// FREE: clear.  GRACED: on occupied cells, but no deeper than the robot already is.
  /// BLOCKING: the internal AEB brakes for this.  BEYOND: occupied, but past the AEB's
  /// lookahead -- the brake does not look there yet.
  enum class FootprintVerdict { FREE, GRACED, BLOCKING, BEYOND };
  /// Record what each footprint test along the plan decided, so the markers show the
  /// checks' own answers rather than a second opinion computed separately.
  void record_footprint_debug(const autoware_planning_msgs::msg::Trajectory & traj);
  void append_footprint_markers(
    visualization_msgs::msg::MarkerArray & markers, const rclcpp::Time & now) const;
  void on_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void on_force_recovery(
    const autoware_stuck_recovery_msgs::srv::ForceRecovery::Request::SharedPtr request,
    const autoware_stuck_recovery_msgs::srv::ForceRecovery::Response::SharedPtr response);

  // ------------------------------------------------------------------
  // State
  // ------------------------------------------------------------------
  Param param_{};
  Mode mode_{Mode::DETECT_ONLY};
  State state_{State::NOMINAL};
  std::string abort_reason_{};

  rclcpp::Time state_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time episode_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time stopped_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time commanded_but_still_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time clear_since_{0, 0, RCL_ROS_TIME};
  /// When the heading last came inside transit_yaw_tolerance_rad.
  rclcpp::Time transit_aligned_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time cooldown_until_{0, 0, RCL_ROS_TIME};
  bool is_stopped_{false};

  // [CROSSING-FENCE 2026-12-08]
  struct FenceLanelet
  {
    lanelet::Id id{lanelet::InvalId};
    lanelet::BasicPolygon2d polygon{};
  };
  std::vector<FenceLanelet> fence_{};             // this episode's fence
  std::vector<FenceLanelet> fence_zone_crossings_{};
  std::optional<lanelet::Id> fence_hit_{};        // the last relayed plan was cut at it
  std::optional<geometry_msgs::msg::Pose> fence_stop_pose_{};  // where the cut plan ends
  struct FenceLatch
  {
    lanelet::Id fence_id{lanelet::InvalId};
    std::vector<FenceLanelet> zone_crossings{};
    geometry_msgs::msg::Pose pose{};
  };
  std::optional<FenceLatch> fence_latch_{};       // no new recovery while set
  bool commanded_but_still_{false};
  bool corridor_clear_{false};

  uint32_t episode_id_{0};
  // Stop source this episode was opened on.  STOP_BEHIND needs a different exit test
  // from a normal blockage: its corridor reads clear from the very first tick.
  uint8_t episode_stop_source_{0};
  // When the emergency brake first went on, to tell a passing hazard from a dead plan.
  rclcpp::Time aeb_hold_since_{0, 0, RCL_ROS_TIME};
  bool aeb_holding_{false};
  std::string aeb_reason_;
  /// Fraction of the last recovery grid that is occupied.  A real grid is mostly wall,
  /// because everything off the road is painted occupied; a nearly empty one means the
  /// road layer was never filled.  See the check in step_probe().
  double grid_occupied_fraction_{0.0};
  uint16_t attempts_{0};

  geometry_msgs::msg::Pose entry_pose_{};
  geometry_msgs::msg::Pose last_pose_{};
  bool has_last_pose_{false};
  double progress_since_entry_m_{0.0};

  std::vector<geometry_msgs::msg::Pose> reference_path_{};
  // [RECOVERY-ALWAYS 2026-12-10] Velocity of each reference_path_ point, when the reference
  // came from the behavior path (empty otherwise).
  std::vector<double> reference_velocity_{};
  bool always_{false};
  autoware_planning_msgs::msg::Path::ConstSharedPtr behavior_path_{};
  rclcpp::Time behavior_path_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time preset_checked_at_{0, 0, RCL_ROS_TIME};
  bool always_reference_from_path_{false};
  bool following_reference_{false};
  std::optional<autoware_planning_msgs::msg::Trajectory> frenet_trajectory_{};
  std::optional<rclcpp::Time> frenet_blocked_since_{};
  // [RECOVERY-ALWAYS 2026-12-10] Where and when the recovery AEB made frenet hand over to A*.
  // Frenet judged that path clear and would pick it again at once; it waits for the robot to
  // have moved on (or for a timeout) before taking over again.
  std::optional<geometry_msgs::msg::Pose> frenet_aeb_handover_pose_{};
  rclcpp::Time frenet_aeb_handover_at_{0, 0, RCL_ROS_TIME};
  double frenet_target_d_{0.0};
  bool goal_holding_{false};
  int frenet_side_{0};  // -1 right, 0 none, +1 left
  bool frenet_locked_{false};    // a disable_frenet zone is on the frenet horizon
  bool frenet_crossing_{false};  // on a pre_road_crossing / road_crossing lanelet
  // [RECOVERY-ALWAYS 2026-12-10] A* that finds nothing for its goal publishes nothing, so the
  // rolling goal used to be aimed at for ever.  After goal_retry_sec without a usable plan the
  // goal is moved: other poses along the path, nearer first, shifted sideways.
  bool always_alt_goal_{false};
  std::vector<geometry_msgs::msg::Pose> always_failed_goals_{};
  rclcpp::Time always_plan_ok_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time always_goal_set_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time always_astar_since_{0, 0, RCL_ROS_TIME};
  void always_handle_astar_starvation();
  bool always_place_alternative_goal();
  bool always_goal_failed_before(const geometry_msgs::msg::Pose & pose) const;
  // [RECOVERY-ALWAYS 2026-12-10] Perception objects, as whole shapes: the points layer holds
  // only the faces the lidar sees (a parked car is a bumper-wide line with an empty body).
  autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr objects_{};
  rclcpp::Time objects_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr sub_objects_{};
  bool aeb_points_only_{false};
  std::optional<rclcpp::Time> reference_clear_since_{};
  void update_reference_following();
  rclcpp::Subscription<autoware_planning_msgs::msg::Path>::SharedPtr sub_behavior_path_{};
  std::optional<geometry_msgs::msg::Pose> escape_goal_{};
  std::vector<geometry_msgs::msg::Pose> goal_candidates_{};
  size_t goal_index_{0};
  rclcpp::Time last_valid_plan_{0, 0, RCL_ROS_TIME};
  int failed_goal_tries_{0};
  bool start_blocked_{false};
  /// Consecutive unexplained-but-clear releases; reset as soon as the robot moves.
  int unknown_releases_{0};
  /// uuid of the route last seen, so a genuinely new mission can be told from a
  /// re-publication of the same one.
  std::array<uint8_t, 16> prev_route_uuid_{};
  bool have_route_uuid_{false};
  /// Set by the route callback, acted on by on_timer so the reset never races the state
  /// machine from a subscription thread.
  bool route_changed_{false};
  /// True once arrival has already been acted on, so it is handled once per route.
  bool arrival_handled_{false};

  /// Wipe every trace of the current episode and return to NOMINAL.  Used when the
  /// mission itself changes underneath the state machine.
  void reset_for_new_mission(const std::string & why);
  /// When the corridor last STOPPED reading clear during an unexplained SUSPECT.
  rclcpp::Time unknown_clear_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time spent_since_{0, 0, RCL_ROS_TIME};
  CorridorResult last_sweep_{};
  /// Footprint boxes from the last relay, with the verdict each one got.
  std::vector<std::pair<geometry_msgs::msg::Pose, FootprintVerdict>> footprint_debug_{};

  uint8_t stop_source_{0};
  std::string stop_source_module_{};
  bool legit_stop_{false};
  std::string legit_reason_{};
  rclcpp::Time map_stop_since_{0, 0, RCL_ROS_TIME};
  bool map_stop_active_{false};

  // [TURN-IN-PLACE 2026-11-05]
  MissionDirection mission_direction_{MissionDirection::AUTO};
  autoware_turn_in_place_msgs::msg::TurnInPlaceSupervisorState::ConstSharedPtr
    turn_in_place_state_{};
  /// Receipt time on this node's clock: freshness is judged here, not by the sender's stamp.
  rclcpp::Time turn_in_place_received_at_{0, 0, RCL_ROS_TIME};
  /// The gate verdict this tick, and what was last logged (so transitions log once).
  bool turn_in_place_holding_{false};
  std::optional<TurnInPlaceGateStatus> turn_in_place_logged_status_{};
  uint8_t turn_in_place_logged_state_{0};

  // ------------------------------------------------------------------
  // Latest inputs
  // ------------------------------------------------------------------
  nav_msgs::msg::Odometry::ConstSharedPtr odom_{};
  autoware_vehicle_msgs::msg::VelocityReport::ConstSharedPtr velocity_{};
  autoware_control_msgs::msg::Control::ConstSharedPtr control_cmd_{};
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr trajectory_{};
  rclcpp::Subscription<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr sub_map_{};
  autoware::route_handler::RouteHandler route_handler_{};
  bool map_ready_{false};

  // --- recovery presets -----------------------------------------------------------------
  //
  // One freespace_planner instance per preset, each launched with its own footprint and
  // lattice, each on its own topics.  SELECTION IS ARMING: the supervisor publishes the
  // "Parking" scenario to exactly one preset's scenario topic and EMPTY to the rest, and a
  // planner that is not armed does not plan at all (freespace utils.cpp is_active).  No
  // parameter is ever mutated, nothing is set on a remote node, and the two instances cannot
  // inherit each other's stale goals because their route topics are separate -- that matters,
  // the route topic is transient_local and a latched goal has sent the robot to a previous
  // scenario's destination before.
  //
  // The costmap is shared: resolution is accuracy, not permissiveness, so every preset wants
  // it equally sharp.  It therefore has its OWN arming topic, armed whenever recovery runs,
  // independent of which preset is selected.
  //
  // The preset is chosen ONCE per episode and held.  Choosing per cycle would mean a robot
  // that entered a tagged region under a relaxed margin loses it the moment it crosses out --
  // and then every plan out of where it already is gets rejected.  Stranded by a permission
  // withdrawn after it was used.
  struct RecoveryPreset
  {
    std::string name{};
    double aeb_margin_m{};
    double goal_shape_margin_m{};
    /// How long a goal is given to produce a usable plan before it is abandoned.  Per preset
    /// because it is really a budget for the freespace instance behind the preset, and those
    /// instances are deliberately not equally fast: the narrow instance runs turning_steps 3,
    /// which triples A*'s branching factor, so the same wall clock buys it far fewer
    /// expansions.  Measured on the gate, the narrow instance spent 650 ms per cycle against a
    /// shared 2.0 s budget -- barely three attempts before the goal was thrown away, out of a
    /// 60 s episode.  A slower searcher needs a longer leash, not a shorter episode.
    double goal_retry_sec{};
    /// Lateral clearance, obstacle to footprint, required before this preset may hand the
    /// robot back to lane driving.  See handback_clearance_ok().
    double handback_margin_m{};
    /// 2026-11-23 per-preset timing and speed (default: the global values).  The road-crossing
    /// preset recovers fast: a robot stopped on a live road must not stand there.
    /// How long SUSPECT waits before recovering (after the 1 s stop debounce).
    double suspect_timeout_sec{};
    /// Recovery speed limit [m/s] (global recovery_speed_limit_mps is capped at 0.5; a preset
    /// may go up to kMaxPresetSpeedMps).
    double speed_limit_mps{};
    /// Recovery AEB look-ahead along the plan [m]; longer for a faster preset.
    double aeb_lookahead_m{};
    /// true: `disable_recovery` is checked at base_link only (not the bumpers), so a robot on
    /// the crossing whose rear bumper is still on the tagged pre may recover.
    bool disable_recovery_base_link_only{false};
    std::string scenario_topic{};
    rclcpp::Publisher<autoware_internal_planning_msgs::msg::Scenario>::SharedPtr pub_scenario{};
    rclcpp::Publisher<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr pub_route{};
    rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr sub_full_traj{};
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_completed{};
  };
  /// Arms the shared costmap.  Separate from every preset's scenario topic precisely so
  /// that disarming a preset never disarms the grid the other preset needs.
  rclcpp::Publisher<autoware_internal_planning_msgs::msg::Scenario>::SharedPtr
    pub_costmap_scenario_{};
  std::vector<RecoveryPreset> presets_{};
  /// Index into presets_, latched for the whole episode.  0 is always the fallback.
  size_t active_preset_{0};
  /// Build presets_ from parameters.  With no preset list configured this makes a single
  /// preset from the legacy topic_out_* parameters, i.e. exactly the previous behaviour.
  void build_recovery_presets();
  /// Pick the preset for the episode about to start, from the lanelet under ego.  Latches
  /// active_preset_ and logs the choice; falls back to index 0 when the tag is absent,
  /// unparsable, or names a preset that was not configured.
  void select_preset_for_episode();
  const RecoveryPreset & preset() const { return presets_.at(active_preset_); }
  bool route_handler_ready_{false};
  autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr route_{};
  autoware_adapi_v1_msgs::msg::RouteState::ConstSharedPtr route_state_{};
  autoware_adapi_v1_msgs::msg::OperationModeState::ConstSharedPtr operation_mode_{};
  autoware_vehicle_msgs::msg::ControlModeReport::ConstSharedPtr control_mode_{};
  autoware_vehicle_msgs::msg::GearReport::ConstSharedPtr gear_{};
  autoware_internal_planning_msgs::msg::Scenario::ConstSharedPtr scenario_{};
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_{};
  rclcpp::Time grid_at_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr points_grid_{};
  rclcpp::Time points_grid_at_{0, 0, RCL_ROS_TIME};
  /// When the robot last started standing still inside RECOVERY.  recovery_timeout_sec is
  /// measured from here, not from state_since_: see the abort in handle_recovery().
  rclcpp::Time recovery_still_since_{0, 0, RCL_ROS_TIME};
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr recovery_trajectory_{};
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr freespace_trajectory_{};
  /// The whole plan freespace_trajectory_ is a segment of, cusps and all.
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr freespace_full_trajectory_{};
  rclcpp::Time freespace_full_at_{0, 0, RCL_ROS_TIME};
  /// The verdict on the last whole plan judged, keyed by that plan's header stamp and size
  /// (freespace stamps a plan once, when it is made).  Judging once matters: the ground
  /// budget is checked against where the robot was when the plan was made, and a plan
  /// half driven must not be re-judged with its own first leg already counted against it.
  struct FullPlanVerdict
  {
    builtin_interfaces::msg::Time stamp{};
    size_t size{0};
    bool acceptable{false};
    std::string reason{};
  };
  std::optional<FullPlanVerdict> full_plan_verdict_{};
  /// Since when the segment in hand has not been found on the whole plan in hand.
  /// The plan being executed, its cusp indices, and the current segment [seg_prev_,
  /// seg_target_].  Kept across new goals and new freespace plans until one is adopted in
  /// its place, so the robot never has to stop to change plans.
  std::optional<autoware_planning_msgs::msg::Trajectory> adopted_plan_{};
  std::vector<size_t> adopted_reversing_{};
  size_t seg_prev_{0};
  size_t seg_target_{0};
  /// [PLAN-HOLD] When the plan in hand was adopted, and the goal publication it answers.
  rclcpp::Time adopted_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time adopted_route_at_{0, 0, RCL_ROS_TIME};
  /// Stamp of the last freespace plan considered, so each one is looked at once.
  std::optional<builtin_interfaces::msg::Time> last_candidate_stamp_{};
  rclcpp::Time goal_reselected_at_{0, 0, RCL_ROS_TIME};
  /// Where the robot was when the brake sent TRANSIT back to RECOVERY.
  std::optional<geometry_msgs::msg::Pose> transit_fallback_pose_{};
  /// Internal AEB hysteresis timers, and whether the current brake must bypass the onset.
  std::optional<rclcpp::Time> aeb_raw_since_{};
  std::optional<rclcpp::Time> aeb_clear_since_{};
  bool aeb_immediate_{false};
  bool overspeed_braking_{false};
  /// Furthest the robot has got along the reference path this episode, kept as a pose so
  /// it survives the reference path being recaptured.
  std::optional<geometry_msgs::msg::Pose> furthest_pose_{};
  /// How far back along the path from furthest_pose_ the robot now is.
  double ground_given_m_{0.0};
  /// Total distance driven against the mission this session, for the record only.
  double counter_mission_total_m_{0.0};
  /// When the current episode's route was published, and when the freespace plan we hold
  /// arrived.  A plan that predates the route belongs to an older goal.
  rclcpp::Time route_published_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time freespace_traj_at_{0, 0, RCL_ROS_TIME};
  bool recovery_completed_{false};
  autoware_internal_debug_msgs::msg::Int32Stamped::ConstSharedPtr road_crossing_state_{};
  uint8_t emergency_code_{0};
  int16_t robot_fsm_{-1};
  bool has_robot_fsm_{false};
  std::map<std::string, autoware_internal_planning_msgs::msg::PlanningFactorArray::ConstSharedPtr>
    planning_factors_{};

  // ------------------------------------------------------------------
  // Interfaces
  // ------------------------------------------------------------------
  rclcpp::TimerBase::SharedPtr timer_{};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_{};
  rclcpp::Subscription<autoware_vehicle_msgs::msg::VelocityReport>::SharedPtr sub_velocity_{};
  rclcpp::Subscription<autoware_control_msgs::msg::Control>::SharedPtr sub_control_cmd_{};
  rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr sub_trajectory_{};
  rclcpp::Subscription<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr sub_route_{};
  rclcpp::Subscription<autoware_active_route_window_msgs::msg::ActiveRouteWindow>::SharedPtr
    sub_active_route_window_{};
  autoware_active_route_window_msgs::msg::ActiveRouteWindow::ConstSharedPtr active_route_window_{};
  rclcpp::Subscription<autoware_adapi_v1_msgs::msg::RouteState>::SharedPtr sub_route_state_{};
  rclcpp::Subscription<autoware_adapi_v1_msgs::msg::OperationModeState>::SharedPtr sub_op_mode_{};
  rclcpp::Subscription<autoware_vehicle_msgs::msg::ControlModeReport>::SharedPtr sub_control_mode_{};
  rclcpp::Subscription<autoware_vehicle_msgs::msg::GearReport>::SharedPtr sub_gear_{};
  rclcpp::Subscription<autoware_internal_planning_msgs::msg::Scenario>::SharedPtr sub_scenario_{};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_grid_{};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_points_grid_{};
  rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr sub_recovery_traj_{};
  rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr
    sub_freespace_full_traj_{};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_recovery_completed_{};
  rclcpp::Subscription<autoware_internal_debug_msgs::msg::Int32Stamped>::SharedPtr
    sub_road_crossing_{};
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_emergency_{};
  rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr sub_robot_fsm_{};
  rclcpp::Subscription<autoware_turn_in_place_msgs::msg::TurnInPlaceSupervisorState>::SharedPtr
    sub_turn_in_place_state_{};  // [TURN-IN-PLACE 2026-11-05]
  std::vector<rclcpp::Subscription<autoware_internal_planning_msgs::msg::PlanningFactorArray>::
                SharedPtr>
    sub_factors_{};

  rclcpp::Publisher<autoware_internal_planning_msgs::msg::Scenario>::SharedPtr pub_scenario_{};
  rclcpp::Publisher<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr pub_route_{};
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_force_recovery_{};
  rclcpp::Publisher<autoware_stuck_recovery_msgs::msg::RecoveryState>::SharedPtr pub_state_{};
  rclcpp::Publisher<autoware_internal_debug_msgs::msg::Int32Stamped>::SharedPtr pub_state_int_{};
  rclcpp::Publisher<autoware_stuck_recovery_msgs::msg::StuckDiagnosis>::SharedPtr pub_diagnosis_{};
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_{};
  /// The goal actually handed to freespace, as a plain PoseStamped so it can be shown
  /// with an RViz Pose display or echoed straight from the command line.
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_escape_goal_{};
  /// The recovery trajectory scenario_selector consumes.  The supervisor is the single
  /// publisher here, and it only ever relays freespace's plan.
  rclcpp::Publisher<autoware_planning_msgs::msg::Trajectory>::SharedPtr pub_recovery_traj_{};

  rclcpp::Service<autoware_stuck_recovery_msgs::srv::ForceRecovery>::SharedPtr srv_force_{};

  std::unique_ptr<diagnostic_updater::Updater> diagnostics_{};

  double vehicle_width_m_{0.78};
  double base_to_front_m_{0.9};
  double base_to_rear_m_{0.3};
  bool force_requested_{false};
};

}  // namespace autoware::stuck_recovery_supervisor

#endif  // AUTOWARE__STUCK_RECOVERY_SUPERVISOR__STUCK_RECOVERY_SUPERVISOR_NODE_HPP_
