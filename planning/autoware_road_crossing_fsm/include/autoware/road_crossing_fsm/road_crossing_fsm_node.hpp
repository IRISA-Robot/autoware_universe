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

#ifndef AUTOWARE__ROAD_CROSSING_FSM__ROAD_CROSSING_FSM_NODE_HPP_
#define AUTOWARE__ROAD_CROSSING_FSM__ROAD_CROSSING_FSM_NODE_HPP_

#include <rclcpp/rclcpp.hpp>

// AdAPI
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/msg/route_state.hpp>
#include <autoware_adapi_v1_msgs/srv/change_operation_mode.hpp>
#include <autoware_adapi_v1_msgs/srv/clear_route.hpp>

#include <autoware_internal_debug_msgs/msg/int32_stamped.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_active_route_window_msgs/msg/active_route_window.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_road_crossing_msgs/msg/pedestrian_light_state.hpp>
#include <autoware_road_crossing_msgs/msg/pedestrian_light_target.hpp>
#include <autoware_road_crossing_msgs/msg/road_crossing_gate.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "autoware/road_crossing_fsm/crossing_light_rule.hpp"
#include "autoware/road_crossing_fsm/direction_utils.hpp"
#include "autoware/road_crossing_fsm/vehicle_check.hpp"

#include <autoware/route_handler/route_handler.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <array>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace autoware::road_crossing_fsm
{

// ---------------------------------------------------------------------------
// FSM state enum (published as Int32Stamped for PlotJuggler)
//
// Values are stable — do NOT renumber existing states.
//
//   IDLE             = 0
//   APPROACH_PRE     = 1   robot approaching crossing; holding until ego is at the pre
//   AT_PRE           = 2   ego at the pre; one-tick intermediate
//   REROUTING_TO_ALT = 3   Phase A: send robot to alternate crossing
//   ARMED_LIGHT      = 4   at road_crossing; waiting for pedestrian light
//   WAIT_GREEN       = 5   pedestrian light seen; waiting for GREEN
//   CROSSING         = 6   robot traversing the road_crossing lanelet
//   DONE             = 7   episode complete; will reset to IDLE next tick
//   REROUTING_TO_GOAL= 8   Phase B: restore original goal after alt reached
// ---------------------------------------------------------------------------
enum class FsmState : int32_t
{
  IDLE             = 0,
  APPROACH_PRE     = 1,
  AT_PRE           = 2,
  REROUTING_TO_ALT = 3,
  ARMED_LIGHT      = 4,
  WAIT_GREEN       = 5,
  CROSSING         = 6,
  DONE             = 7,
  REROUTING_TO_GOAL = 8,
};

// ---------------------------------------------------------------------------
// Main node
// ---------------------------------------------------------------------------
class RoadCrossingFsmNode : public rclcpp::Node
{
public:
  explicit RoadCrossingFsmNode(const rclcpp::NodeOptions & options);

private:
  // ------------------------------------------------------------------
  // Parameters (loaded once in ctor)
  // ------------------------------------------------------------------
  struct Param
  {
    double update_rate_hz{10.0};
    // Interlock lampu hijau di WAIT_GREEN (interlock.plan.md).  Satuan: tick FSM
    // (1 / update_rate_hz).  Lihat road_crossing_fsm.param.yaml untuk aturan tuning.
    int threshold_merah_valid{3};
    int threshold_hijau_valid{3};
    int threshold_merah_off{10};
    int threshold_hijau_off{3};
    int threshold_interlock_hijau_solid{20};
    bool reroute_enabled{true};
    double reroute_cooldown_sec{60.0};
    // Interlock params for REROUTING_TO_ALT step3 → REROUTING_TO_GOAL transition.
    // Both conditions must be satisfied simultaneously before rerouting back to goal.
    double reroute_min_time_sec{5.0};  // [s] min time in the "moving to alternate" sub-phase
    double reroute_min_dist_m{5.0};    // [m] min distance ego must have moved away from pre entry
    // Engage retry interval: how often to re-call change_to_autonomous while waiting
    // for AUTONOMOUS mode (step 2 of both reroute phases).
    double engage_retry_sec{2.0};      // [s] minimum interval between retry engage calls

    // topic / service names
    std::string topic_pedestrian_light;
    std::string topic_gate;
    std::string topic_fsm_state;
    // Interlock status_now (Int32Stamped: 0 NONE, 1 MERAH, 2 HIJAU), for rviz / PlotJuggler.
    std::string topic_light_status;
    std::string topic_route;
    std::string topic_map;
    std::string topic_ego_pose;
    std::string srv_ped_light_detector;
    std::string srv_rotary_aimer;

    // --- Rotary aimer spam-enable ---
    // Topik output rotary aimer; dipakai untuk deteksi apakah aimer sudah running.
    std::string topic_rotary_angle_cmd;
    // Cmd dianggap "fresh" (aimer running) jika umurnya < aim_cmd_fresh_sec detik.
    double aim_cmd_fresh_sec{0.5};
    // Interval minimum (detik) antar kiriman enable ke rotary_aimer selama spam-loop.
    double aim_enable_retry_sec{0.3};
    // ped_light_detector keep-alive: while ARMED_LIGHT/WAIT_GREEN/CROSSING the enable is re-sent
    // every this many seconds (idempotent on the detector side), and a skipped/failed disable is
    // retried.  0 = off (old behaviour: one shot).
    double ped_light_enable_retry_sec{2.0};

    // Jarak (m) dari pre entry di bawahnya aimer diaktifkan dan membidik lampu.
    double aim_approach_dist_m{10.0};
    // false = the body only turns while ego stands still (rotary_aimer, same switch) and, on
    // green, the FSM keeps the road gate HOLD until the aimer has brought the body back to the
    // front -- so it never turns while driving.  true = old behaviour (re-zero while crossing).
    bool rotate_body_while_driving{true};
    double rezero_before_go_tol_deg{1.0};      // aim cmd within this of 0 = body at the front
    // true: GO also waits for the body to stop turning (+ body_settle_sec).  false: GO as soon as
    // the aim command is within rezero_before_go_tol_deg -- the body finishes its last degrees
    // while driving (aimer zero_while_driving).
    bool rezero_before_go_wait_settle{false};
    double rezero_before_go_settle_sec{0.5};   // cmd at 0 this long before GO (body catches up)
    double rezero_before_go_timeout_sec{60.0};  // GO anyway (WARN) after this long
    // Green latch: once the interlock allowed crossing, keep allowing for this long while the
    // light is NOT seen (status NONE) -- the camera loses it when the body turns back to the
    // front.  Cleared by a valid red, by rhythmic green blinking (blink_*), or when it runs
    // out.  0 = no latch.
    double green_latch_sec{30.0};
    // Green right after a valid red is the start of the green phase: it cannot blink yet, so
    // for this long the latch ignores dropouts and blinking alike -- only a valid red clears
    // it.  Must stay below the shortest solid green.  Afterwards the blink check applies.
    double green_latch_red_to_green_sec{18.0};
    // Rhythmic blink = blink_cycles consecutive HIJAU/NONE cycles whose on and off segments
    // both last within [min, max].  A longer segment (solid green, a long dropout) resets
    // the count, so a detector that loses the light now and then is not a blink.
    double blink_on_min_sec{0.1};
    double blink_on_max_sec{1.0};
    double blink_off_min_sec{0.1};
    double blink_off_max_sec{1.0};
    int blink_cycles{2};
    // CROSSING on green with base_link still on the pre: a stop reason (red, blink, latch
    // over) only sends ego back to WAIT_GREEN while it can still stop before the crossing
    // (front gap >= v^2 / (2 * rollback_decel_mps2) + rollback_margin_m); closer than that it
    // keeps going.
    double rollback_decel_mps2{1.0};
    double rollback_margin_m{0.3};
    // Body (rotary) motion from TF base_frame -> body_frame (encoder_body).  While the body
    // turns -- yaw rate or aim command rate above body_moving_rate_deg_s -- and for
    // body_settle_sec after (late frames from a busy PC), the light seen is not trusted: the
    // green latch cannot be cleared, and GO after the re-zero waits for the settle.
    std::string body_base_frame{"base_link"};
    std::string body_frame{"body_link"};
    double body_moving_rate_deg_s{2.0};
    double body_settle_sec{1.0};
    // Latch from red -> green: a red clears it only when seen from a good view -- ROI centre
    // within latch_red_max_roi_offset of the image centre -- for latch_red_min_sec.
    double latch_red_max_roi_offset{0.4};
    double latch_red_min_sec{1.0};
    // Any other latch (green without a long red first): a red clears it once seen this long
    // (false reds from a poor view last up to ~2 s, real ones tens of seconds).
    double latch_plain_red_min_sec{2.0};
    // The red -> green latch needs a red seen this long before the green (a flicker is not the
    // start of a green phase); a shorter red arms the plain latch instead.
    double red_to_green_min_red_sec{2.0};
    // true: GO only inside a green phase that began after a red held red_to_green_min_red_sec,
    // and only within green_go_window_sec of that green's start.  A green seen first (no red
    // before it) or a green after a short red (a blinking green misread) never gives GO: wait
    // for the next red.  false: the old rules (red -> green edge, or a solid green).
    bool require_red_before_green{true};
    double green_go_window_sec{18.0};
    // ... and that green must be seen continuously (no red, status never left HIJAU) at least
    // this long before it gives GO: a misread green blip of a few ticks after a red is not a
    // green phase (2026-11-10: 0.3 s blips after a clear red gave GO three times).
    double green_min_on_before_go_sec{1.0};
    // After GO_GREEN while ego is still on the pre: a NONE shorter than this does not send ego
    // back to WAIT_GREEN (red does at once).  See crossing_light_rule.hpp.  0 = old behaviour.
    double crossing_none_tolerance_sec{1.0};
    // require_red_before_green: the green must appear at most this long after the last tick
    // with status MERAH, else it is not a sure phase start (view covered through the solid
    // green, opened in the blinking green): wait for the next red.  < 0 = off.
    double red_to_green_max_gap_sec{1.0};
    // Operator override (PedestrianLightState.source == SOURCE_MANUAL, from
    // pedestrian_light_arbiter): valid while the last manual message is younger than this.
    // The arbiter re-sends it at 10 Hz; older = the override is gone, back to the detector.
    double manual_light_timeout_sec{0.5};
    // Vehicle check before GO (vehicle_check.hpp): a vehicle of vehicle_check_labels whose
    // footprint is within (robot width / 2 + vehicle_check_lateral_margin_m) of the planned
    // path over the crossing holds the robot at the line.  Only before it starts (WAIT_GREEN),
    // also on an operator GREEN and on crossings without a light.  false = off (old behaviour).
    bool vehicle_check_enable{false};
    std::string topic_objects{"/perception/object_recognition/objects"};
    std::vector<std::string> vehicle_check_labels{"CAR", "TRUCK", "BUS", "TRAILER"};
    double vehicle_check_lateral_margin_m{0.1};
    // > 0: also sweep each vehicle's footprint along its velocity for this long (straight
    // line) -- a car about to drive onto the path holds too.  0 = position now only.
    double vehicle_check_lookahead_sec{0.0};
    double vehicle_check_min_speed_mps{0.5};   // slower than this: no sweep (standing / noise)
    double vehicle_check_clear_sec{1.0};       // path free this long before GO is allowed again
    // Objects older than this (or none yet) = perception not running -> hold (fail safe).
    double vehicle_check_objects_timeout_sec{1.0};
    double vehicle_width_m{0.0};               // wheel_tread + left / right overhang
    // true: only turn the body to the light when it is NOT detected from where the body
    // faces now (any camera) for aim_unseen_grace_sec in WAIT_GREEN; a light already seen
    // (red or green) needs no turn -- saves rotary motor work.  Once turned, the aimer stays
    // on until ego goes.  false: aim whenever waiting (old behaviour).
    bool aim_only_if_light_unseen{true};
    double aim_unseen_grace_sec{2.0};
    // A light seen near the image edge counts as unseen too (detection there is poor): the
    // classifier ROI centre, (cx - w/2) / (w/2) from the detector, beyond this |offset| for
    // aim_unseen_grace_sec turns the body.  <= 0 = off.  An offset older than
    // aim_roi_offset_timeout_sec is ignored (seen = no turn, as before).
    double aim_max_roi_offset{0.4};
    double aim_roi_offset_timeout_sec{0.5};
    std::string topic_light_roi_offset{"/perception/road_crossing/pedestrian_light_roi_offset"};
    // PedestrianLightTarget: the light(s) paired with the active crossing.
    std::string topic_target_light{"/planning/road_crossing/target_light"};

    // --- Position gates (mencegah FSM maju sebelum robot sampai di lokasi) ---
    // Jarak (m) dari pre entry di bawahnya ego dianggap "sudah di pre".
    // Harus >= pre_stop_dist_m agar gate aktif saat robot sudah berhenti di pre-stop.
    double pre_arrive_dist_m{3.0};
    // Jarak (m) dari crossing entry di bawahnya ego dianggap "sudah di crossing".
    double crossing_arrive_dist_m{1.5};
    // [m] ego moving more than this in one FSM tick = relocalized → reset the episode.
    double relocalize_jump_m{2.0};
    // --- Safety-timeout watchdogs (defensive, additive — do not gate normal-path exits) ---
    // CROSSING (state 6) safety timeout: its only normal exit is egoPastCrossingExit()
    // (a centerline-projection check), which can permanently fail to register "past exit"
    // if is_driving_forward_ flips near/inside the crossing lanelet (bidirectional-driving
    // reverse scenario). If ego is stuck in CROSSING longer than this, force the SAME
    // cleanup as the normal exit path (DONE + GO gates + disable detectors), logged loudly
    // as a safety-timeout-forced exit, not a normal geometric exit.
    double crossing_timeout_sec{60.0};
    // Engage-wait absolute timeout for REROUTING_TO_ALT/REROUTING_TO_GOAL step2: total time
    // allowed waiting for autonomous_available while retrying change_to_autonomous at
    // engage_retry_sec cadence. If exceeded without ever becoming autonomous, abandon the
    // reroute attempt (resetEpisode + IDLE) instead of retrying forever.
    double engage_timeout_sec{30.0};
  } param_;

  // ------------------------------------------------------------------
  // Subscribers
  // ------------------------------------------------------------------
  rclcpp::Subscription<autoware_road_crossing_msgs::msg::PedestrianLightState>::SharedPtr
    sub_ped_light_;
  rclcpp::Subscription<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr sub_route_;
  // Where ego is on the route, from autoware_active_route_window: on an out-and-back route over
  // overlapping lanelets the closest route lanelet can belong to the other pass.
  rclcpp::Subscription<autoware_active_route_window_msgs::msg::ActiveRouteWindow>::SharedPtr
    sub_active_route_window_;
  autoware_active_route_window_msgs::msg::ActiveRouteWindow::ConstSharedPtr active_route_window_;
  rclcpp::Subscription<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr sub_map_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr sub_trajectory_;
  // Subscriber output rotary aimer — untuk deteksi aimer sudah running (spam-enable).
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_aim_cmd_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_light_roi_offset_;
  rclcpp::Subscription<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr sub_objects_;
  autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr last_objects_;
  rclcpp::Time last_objects_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_vehicle_marker_;

  // AdAPI state subscribers
  rclcpp::Subscription<autoware_adapi_v1_msgs::msg::RouteState>::SharedPtr sub_route_state_;
  rclcpp::Subscription<autoware_adapi_v1_msgs::msg::OperationModeState>::SharedPtr sub_op_mode_;

  // ------------------------------------------------------------------
  // Publishers
  // ------------------------------------------------------------------
  rclcpp::Publisher<autoware_road_crossing_msgs::msg::RoadCrossingGate>::SharedPtr pub_gate_;
  rclcpp::Publisher<autoware_internal_debug_msgs::msg::Int32Stamped>::SharedPtr pub_fsm_state_;
  rclcpp::Publisher<autoware_internal_debug_msgs::msg::Int32Stamped>::SharedPtr pub_light_status_;
  // AdAPI goal publisher (transient_local, reliable, depth 1 — matching auto_cycle_goals.py)
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_goal_;
  // The light(s) paired with the active crossing — detector, aimer and simulator follow it.
  rclcpp::Publisher<autoware_road_crossing_msgs::msg::PedestrianLightTarget>::SharedPtr
    pub_target_light_;

  // ------------------------------------------------------------------
  // Service clients
  // ------------------------------------------------------------------
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr cli_ped_light_detector_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr cli_rotary_aimer_;
  // AdAPI reroute clients
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ClearRoute>::SharedPtr cli_clear_route_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr cli_engage_;

  // ------------------------------------------------------------------
  // Timer
  // ------------------------------------------------------------------
  rclcpp::TimerBase::SharedPtr timer_;

  // ------------------------------------------------------------------
  // State
  // ------------------------------------------------------------------
  FsmState state_{FsmState::IDLE};

  // Latest sensor / map messages (guarded against nullptr)
  nav_msgs::msg::Odometry::SharedPtr last_odom_;
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr last_trajectory_;
  // Ego position at the previous tick, to detect relocalization jumps.
  std::optional<geometry_msgs::msg::Point> prev_tick_position_;
  autoware_map_msgs::msg::LaneletMapBin::SharedPtr last_map_msg_;

  // Route handler wrapping map + route
  autoware::route_handler::RouteHandler route_handler_;
  bool map_initialized_{false};
  bool route_initialized_{false};

  // ------------------------------------------------------------------
  // Bidirectional-driving support (Phase 3c).
  //
  // This node has no access to behavior_velocity_planner_common::PlannerData
  // (that's a different process/package), so direction is derived locally
  // from the subscribed Odometry's longitudinal velocity sign — mirroring
  // what autoware::motion_utils::isDrivingForwardWithTwist() does for a
  // single twist sample. Updated once per tick in updateDrivingDirection()
  // (called from onTimer before any direction-dependent logic runs).
  // Defaults to true (forward) and only flips when |vx| exceeds a small
  // deadband, to avoid chattering while stopped/near-zero speed.
  // ------------------------------------------------------------------
  bool is_driving_forward_{true};
  static constexpr double kDrivingDirectionDeadbandMps{0.05};

  // Debounce for the raw-twist deadband check above: require this many
  // CONSECUTIVE ticks past the deadband, in the same direction, before
  // actually flipping is_driving_forward_. Guards against a single noisy
  // odom sample latching the wrong direction (no recovery path once latched,
  // since checkArmCondition() refuses to arm a new episode while
  // !is_driving_forward_).
  static constexpr int kDrivingDirectionConsecutiveSamples{3};
  int driving_direction_candidate_count_{0};
  // Sign of the candidate direction currently being confirmed (true=forward
  // candidate, false=backward candidate). Only meaningful while
  // driving_direction_candidate_count_ > 0.
  bool driving_direction_candidate_forward_{true};

  // Fallback watchdog: how long (consecutive ticks worth of wall-clock time)
  // the robot has been within the twist deadband — i.e. "near-stationary" —
  // with no fresh direction confirmation from updateDrivingDirection()'s
  // normal twist path. Once this exceeds kNearStationaryFallbackSec, direction
  // is instead derived geometrically from the route (see
  // deriveDrivingDirectionFromRoute()) rather than leaving is_driving_forward_
  // latched at a possibly-stale value forever.
  std::optional<rclcpp::Time> near_stationary_since_;
  static constexpr double kNearStationaryFallbackSec{2.0};

  // Recompute is_driving_forward_ from last_odom_->twist.twist.linear.x.
  // No-op (keeps previous value) if last_odom_ is null. Requires
  // kDrivingDirectionConsecutiveSamples consecutive samples past the deadband
  // (in the same direction) before flipping is_driving_forward_, to reduce
  // false latches from a single noisy sample. If the robot has been within
  // the deadband (near-stationary) for more than kNearStationaryFallbackSec,
  // falls back to deriveDrivingDirectionFromRoute() instead of leaving
  // is_driving_forward_ stuck at whatever it last was.
  void updateDrivingDirection();

  // Geometric fallback for direction-of-travel when the twist signal is
  // uninformative (near-stationary for a while). Reuses the same geometric
  // idea as autoware::motion_utils::isDrivingForward() / the underlying
  // autoware_utils_geometry::is_driving_forward() helper (compare ego's own
  // orientation against the azimuth toward the next point ahead on the
  // path) — except sourced from the route centerline via route_handler_
  // (this node has no Trajectory/Path subscription, only the route). Returns
  // nullopt if it cannot be determined (e.g. ego not resolvable on route).
  std::optional<bool> deriveDrivingDirectionFromRoute() const;
  // Direction of the planned trajectory at ego (forward = its orientation agrees with the
  // way it runs).  Right for lanelets the route traverses against their drawing direction.
  std::optional<bool> deriveDrivingDirectionFromTrajectory() const;

  // The route lanelet ego is on: the active route window's, when a fresh valid one exists for
  // this route, else the closest route lanelet (the previous behaviour).
  bool egoRouteLanelet(lanelet::ConstLanelet * lanelet) const;

  // Ordered sequence of lanelet IDs extracted from the mission-planner route.
  // Populated in onRoute() from msg->segments[i].preferred_primitive.id (in route order).
  // Refreshed on every onRoute call so reroute acks update the sequence immediately.
  // Used by checkArmCondition() and findAlternateInNextBranches() to resolve
  // crossing/pre/alternate lanelets from the route topology rather than BFS from ego.
  std::vector<lanelet::Id> route_lanelets_;

  // Goal capture: only store on first route that is NOT triggered by our own re-route
  std::optional<geometry_msgs::msg::Pose> original_goal_;

  // Reroute phase tracking:
  //   our_reroute_pending_phase_ == 0  → no pending reroute
  //   our_reroute_pending_phase_ == 1  → Phase A (REROUTING_TO_ALT) goal published, not yet acked
  //   our_reroute_pending_phase_ == 2  → Phase B (REROUTING_TO_GOAL) goal published, not yet acked
  int our_reroute_pending_phase_{0};

  // Active crossing lanelets for this crossing episode.
  // active_pre_id_     = the pre_road_crossing lanelet (nullopt if none found or
  //                      ego approaches road_crossing directly without a pre)
  // active_crossing_id_ = the road_crossing lanelet (always set when episode is active)
  std::optional<lanelet::Id> active_pre_id_;
  std::optional<lanelet::Id> active_crossing_id_;

  // Only written by the (unreachable) reroute path.  Arming no longer needs suppression:
  // it only happens on the pre of a crossing, and a finished crossing leaves ego past it.
  std::optional<lanelet::Id> suppressed_crossing_id_;

  // Set on the first ARMED_LIGHT tick (entry-action guard); cleared when the episode crosses.
  std::optional<rclcpp::Time> light_timeout_start_;
  // CROSSING: since when the interlock status is NONE (reset on every state change).
  std::optional<rclcpp::Time> crossing_none_since_;
  // Last operator override message (source MANUAL): when, and whether it said GREEN.
  std::optional<rclcpp::Time> manual_stamp_;
  bool manual_green_{false};
  crossing_light::Manual manual_logged_{crossing_light::Manual::NONE};

  // Vehicle check (vehicle_check_enable): last tick a vehicle touched the path, object uuids
  // seen as a vehicle this episode (a label that flips to UNKNOWN keeps counting), the logged
  // state, and whether markers are on screen.
  std::optional<rclcpp::Time> vehicle_last_hit_;
  std::set<std::array<uint8_t, 16>> vehicle_uuids_;
  bool vehicle_blocked_logged_{false};
  bool vehicle_marker_shown_{false};
  // The vehicle check ran in CROSSING last tick (ego still on the pre): keep its markers.
  bool vehicle_check_in_crossing_{false};
  std::string vehicle_block_reason_;
  // True = a vehicle is on / about to enter the path (or no fresh objects): hold the GO.
  // Fills vehicle_block_reason_ and publishes the debug markers.
  bool vehicleBlocksCrossing(const rclcpp::Time & now);
  void clearVehicleMarkers();

  // CROSSING safety-timeout timer (defensive watchdog #1).
  // Set once at each WAIT_GREEN -> CROSSING transition (green / bypass / timeout-fallback).
  // If ego is still in CROSSING after crossing_timeout_sec, the CROSSING handler forces
  // the same cleanup as a normal exit, logging a distinct safety-timeout WARN.
  // Reset in resetEpisode().
  std::optional<rclcpp::Time> crossing_timeout_start_;

  // True when the CROSSING episode was initiated by a GREEN pedestrian light.
  // Set at the WAIT_GREEN → CROSSING (green) transition.
  // Cleared at bypass → CROSSING and timeout → CROSSING transitions.
  // Reset to false in resetEpisode().
  // Used by the CROSSING-state handler to persist GO_GREEN while the robot
  // traverses the crossing (so the behavior module sees GO_GREEN reliably).
  bool road_cross_is_green_{false};

  // Pedestrian light(s) paired with active_crossing_id_, resolved once at arming from the
  // crossing's direction tag (forward_pedestrian_tf / reverse_pedestrian_tf) so the target
  // cannot flip mid-episode.  Empty = the crossing has no light: WAIT_GREEN goes straight
  // to GO.  Cleared in resetEpisode().
  std::vector<int64_t> active_light_ids_;
  uint8_t active_light_direction_{
    autoware_road_crossing_msgs::msg::PedestrianLightTarget::FORWARD};
  // Index of active_crossing_id_ in route_lanelets_ (set at arming; an out-and-back route can
  // hold the same lanelet twice).
  std::optional<size_t> active_crossing_route_idx_;
  // Ego moving against the route's travel order during an episode since (retrace guard).
  std::optional<rclcpp::Time> against_route_since_;

  // Interlock lampu hijau (interlock.plan.md): state yang di-reset tiap penyeberangan
  // (masuk ARMED_LIGHT dan resetEpisode()).
  // Values are published on topic_light_status — keep them stable.
  enum class LightStatus : uint8_t { NONE = 0, MERAH = 1, HIJAU = 2 };
  struct LightInterlock
  {
    // Diset onPedLight() dari lampu pasangan sejak tick terakhir; dibaca & dikosongkan
    // tiap tick.  Pesan NONE/BLANK (atau dari lampu lain) tidak menghapus deteksi.
    bool merah_seen{false};
    bool hijau_seen{false};
    uint16_t prev_counter_merah_detected{0};
    uint16_t prev_counter_hijau_detected{0};
    uint16_t counter_merah_detected{0};
    uint16_t counter_hijau_detected{0};
    uint16_t counter_merah_not_detected{0};
    uint16_t counter_hijau_not_detected{0};
    bool status_merah_valid{false};
    bool status_hijau_valid{false};
    LightStatus status_now{LightStatus::NONE};
    LightStatus prev_status{LightStatus::NONE};
    bool red_to_green{false};     // Rule 1, latched while green stays continuous
    uint16_t red_ticks_before_green{0};  // red detections before the last red -> green
    // require_red_before_green: a red held long enough was seen (armed for the next green),
    // its length in ticks, and ticks since the green phase after it began (-1 = none).
    bool red_phase_ok{false};
    uint16_t red_phase_ticks{0};
    int green_phase_ticks{-1};
    int green_stable_ticks{0};    // consecutive ticks with status HIJAU (reset on anything else)
    bool green_go_reached{false}; // this green phase reached green_min_on_before_go_sec
    int red_run_ticks{0};         // MERAH ticks since the last HIJAU (NONE pauses, HIJAU resets)
    int ticks_since_red{1 << 20};  // ticks since the last tick with status MERAH
    bool allows_crossing{false};  // Rule 1 || Rule 2
  } interlock_;

  // Green latch state (see green_latch_sec).
  std::optional<rclcpp::Time> green_latch_since_;
  bool green_latch_from_red_{false};  // armed on red -> green (green_latch_red_to_green_sec)
  // Rhythmic blink tracking (updateBlink()), reset when the latch is armed / cleared.
  struct BlinkTracker
  {
    LightStatus last{LightStatus::NONE};
    std::optional<rclcpp::Time> seg_start;  // start of the current HIJAU / NONE segment
    double last_on_sec{-1.0};               // last complete HIJAU segment, -1 = none yet
    int cycles{0};                          // consecutive blink-like on/off cycles
  } blink_;

  // aim_only_if_light_unseen: since when the light has been unseen (status NONE) in
  // WAIT_GREEN, and whether the aimer was needed (sticky until ego goes / the episode ends).
  std::optional<rclcpp::Time> light_unseen_since_;
  bool aim_needed_{false};
  // Latest ROI offset from the detector (aim_max_roi_offset).
  std::optional<rclcpp::Time> last_roi_offset_time_;
  double last_roi_offset_{0.0};

  // Re-route state
  std::optional<rclcpp::Time> last_reroute_time_;
  std::set<lanelet::Id> reroute_blocklist_;  // alternate IDs already attempted

  // Timestamp set once when REROUTING_TO_ALT enters sub-step 3 (engage sent, gates released).
  // Used together with reroute_min_dist_m to guard the transition to REROUTING_TO_GOAL.
  // Reset in resetRerouteSubstep() and resetEpisode().
  std::optional<rclcpp::Time> reroute_alt_move_start_;

  // The alternate lanelet selected for the current reroute episode.
  std::optional<lanelet::Id> active_alt_id_;

  // Detectors enabled state (track to avoid redundant service calls)
  // Desired ped_light_detector state: the last value passed to setDetectorEnabled for it.
  bool ped_light_detector_enabled_{false};
  // Last enable/disable sent (or skipped) to ped_light_detector, and whether that attempt
  // failed (service not ready / FAILED reply) -- drives keepPedLightDetectorState().
  rclcpp::Time last_ped_light_send_{0, 0, RCL_ROS_TIME};
  bool ped_light_send_failed_{false};

  // --- Rotary aimer spam-enable state ---
  // Waktu terakhir menerima pesan /control/rotary_angle_cmd (inisialisasi 0/lama).
  // Dipakai untuk cek apakah aimer sudah running (cmd "fresh").
  rclcpp::Time last_aim_cmd_time_{0, 0, RCL_ROS_TIME};
  // Waktu terakhir mengirim enable ke rotary_aimer (inisialisasi 0/lama).
  // Dipakai untuk throttle pengiriman enable (setiap aim_enable_retry_sec detik).
  rclcpp::Time last_aim_enable_send_{0, 0, RCL_ROS_TIME};
  // Last /control/rotary_angle_cmd value; unset until the aimer has published.
  std::optional<double> last_aim_cmd_value_;
  // rotate_body_while_driving=false: green seen, waiting for the body to face the front.
  std::optional<rclcpp::Time> rezero_before_go_since_;
  std::optional<rclcpp::Time> rezero_at_zero_since_;

  // Body motion (updateBodyMotion()).
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::optional<double> body_yaw_;
  std::optional<rclcpp::Time> body_yaw_stamp_;
  std::optional<double> body_prev_cmd_;
  std::optional<rclcpp::Time> body_prev_cmd_time_;
  std::optional<rclcpp::Time> body_last_moving_;
  bool body_tf_ok_{false};
  bool body_tf_missing_logged_{false};
  // Red seen continuously since (latch_red_min_sec).
  std::optional<rclcpp::Time> red_since_;

  // ------------------------------------------------------------------
  // AdAPI reroute sub-step state machine
  // ------------------------------------------------------------------
  // Sub-step index for REROUTING_TO_ALT and REROUTING_TO_GOAL phases.
  // Each phase runs a 4-step async sequence (see onTimer REROUTING_TO_ALT /
  // REROUTING_TO_GOAL cases):
  //   step 0: call clear_route once (guard: reroute_clear_called_)
  //   step 1: after clear ack (or 1 tick), publish goal pose once (guard: reroute_goal_published_)
  //   step 2: wait route_state==SET AND is_autonomous_mode_available → call change_to_autonomous once
  //           (guard: reroute_engage_called_)
  //   step 3: after engage sent, wait for departure / completion condition
  int reroute_substep_{0};

  // One-shot guards per reroute sequence (reset when starting a new phase).
  bool reroute_clear_called_{false};    // clear_route sent for current phase
  bool reroute_goal_published_{false};  // goal published for current phase
  bool reroute_engage_called_{false};   // change_to_autonomous sent for current phase

  // AdAPI state cache (updated by subscribers, read in timer — no locking needed
  // since ROS2 callbacks and timer run in the same executor thread).
  uint16_t adapi_route_state_{0};           // RouteState::UNKNOWN
  bool adapi_autonomous_available_{false};  // OperationModeState::is_autonomous_mode_available
  // OperationModeState::mode cache.
  // Constants from OperationModeState: UNKNOWN=0, STOP=1, AUTONOMOUS=2, LOCAL=3, REMOTE=4.
  uint8_t adapi_op_mode_{0};                // OperationModeState::mode (UNKNOWN on startup)

  // Throttle timestamp for step-2 engage retries (reset each time a new reroute phase starts).
  std::optional<rclcpp::Time> last_engage_attempt_;

  // Engage-wait absolute-timeout timer (defensive watchdog #2).
  // Set ONCE when first entering the step-2 engage-retry substep of REROUTING_TO_ALT/
  // REROUTING_TO_GOAL (not reset on every retry attempt — tracks TOTAL elapsed time in
  // this substep, not time-since-last-retry). If autonomous_available never becomes true
  // within engage_timeout_sec, the reroute attempt is abandoned (resetEpisode + IDLE).
  // Reset in resetRerouteSubstep() (start of each new phase) and resetEpisode().
  std::optional<rclcpp::Time> engage_wait_start_;

  // Gate flag: true once onRoute() confirms the route published by the CURRENT reroute
  // phase has been acked by the mission planner.  Prevents step-2 from reading a stale
  // adapi_op_mode_ value (which may still be AUTONOMOUS from the OLD route) and short-
  // circuiting the engage call before the new route is actually SET.
  // Reset to false at the start of each new reroute phase (in resetRerouteSubstep()).
  // Set to true in onRoute() when our_reroute_pending_phase_ != 0 (i.e. ack for our goal).
  bool reroute_route_acked_{false};

  // ------------------------------------------------------------------
  // Internal helpers
  // ------------------------------------------------------------------

  // FSM tick (called by timer)
  void onTimer();

  // Callbacks
  void onPedLight(
    const autoware_road_crossing_msgs::msg::PedestrianLightState::SharedPtr msg);
  // Operator override in force now (NONE = follow the detector); logs every change.
  crossing_light::Manual manualNow(const rclcpp::Time & now);
  void onRoute(const autoware_planning_msgs::msg::LaneletRoute::SharedPtr msg);
  void onMap(const autoware_map_msgs::msg::LaneletMapBin::SharedPtr msg);
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
  // Callback output rotary aimer — catat waktu pesan terakhir untuk deteksi running.
  void onAimCmd(const std_msgs::msg::Float32::SharedPtr msg);
  void onLightRoiOffset(const std_msgs::msg::Float32::SharedPtr msg);
  void onAdApiRouteState(const autoware_adapi_v1_msgs::msg::RouteState::SharedPtr msg);
  void onAdApiOpMode(const autoware_adapi_v1_msgs::msg::OperationModeState::SharedPtr msg);

  // FSM transition helpers
  // Returns true if ego is within arm_hops_max lanelets of a tagged lanelet.
  // Fills active_crossing_id_ with the found road_crossing lanelet.
  bool checkArmCondition();

  // Distance from ego to the entry of active_crossing_id_ centerline front [m].
  double distanceToCrossingEntry() const;

  // Distance from ego to the entry of active_pre_id_ centerline front [m].
  // Returns -1.0 if active_pre_id_ is nullopt or map is not ready.
  double distanceToPreEntry() const;

  // Shared implementation for distanceToCrossingEntry()/distanceToPreEntry():
  // arc-length-along-centerline distance from ego to the lanelet's entry point,
  // consistent with how autoware_behavior_velocity_road_crossing_module's
  // scene.cpp measures the stop point (arc-length ahead of ego on the planned
  // path), rather than plain Euclidean distance to a fixed vertex.
  // Returns -1.0 on failure (no id, no odom, map not ready, lookup error).
  double arcLengthDistanceToLaneletEntry(const std::optional<lanelet::Id> & id) const;

  // True if ego is past the exit of active_crossing_id_.
  bool egoPastCrossingExit() const;

  // True if ego's closest lanelet is no longer the active pre lanelet.
  // Used by REROUTING_TO_ALT to detect when ego has departed the pre stop.
  bool egoLeftPreLanelet() const;

  // Find alternate_road_crossing lanelet by inspecting the DIRECT next-branches
  // (1 level only — no BFS/recursion) from ego's current lanelet within the route.
  //
  // Correct topology:
  //   PARENT (current ego lanelet)
  //     ├─ pre_road_crossing   (next branch 0)
  //     └─ alternate_road_crossing  (next branch 1)  ← what we look for
  //
  // Algorithm:
  //   1. getClosestLaneletWithinRoute → ego lanelet (= PARENT while robot is held
  //      ~1 m before the pre stop, i.e. still on the parent lanelet).
  //   2. getNextLanelets(ego) → ITERATE 1 LEVEL ONLY (direct branches; no BFS).
  //   3. For each branch: if tagged "alternate_road_crossing"=="true"
  //      AND NOT in reroute_blocklist_ → return it.
  //   4. If no such branch → nullopt (caller holds at pre).
  std::optional<lanelet::ConstLanelet> findAlternateInNextBranches() const;

  // Compute pose at centerline midpoint of a lanelet (heading from centerline direction).
  geometry_msgs::msg::Pose poseAtCenterlineMid(const lanelet::ConstLanelet & llt) const;

  // Call SetBool service non-blocking (fire-and-forget).
  // quiet: keep-alive re-send -- log only failures (throttled) and the recovery.
  void setDetectorEnabled(
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr & client, bool enable,
    const std::string & name, bool quiet = false);
  // Re-send the desired ped_light_detector state (keep-alive while a light is being watched,
  // retry of a skipped/failed disable).  2026-12-24: the detector had died, the one-shot
  // enable at the next crossing was skipped ("not ready") and never retried.
  void keepPedLightDetectorState(const rclcpp::Time & now);

  // AdAPI reroute helpers (non-blocking, called from timer sub-steps).
  // Returns true if the async call was dispatched, false if service not ready (caller retries).
  bool sendAdApiClearRoute();
  bool sendAdApiPublishGoal(const geometry_msgs::msg::Pose & goal_pose);
  bool sendAdApiEngage();

  // Reset reroute sub-step guards (call when entering a new reroute phase).
  void resetRerouteSubstep();

  // Re-zero the rotary aimer at crossing/reroute transitions — direction-aware
  // (Phase 3c fix site #4). When driving forward, behaves exactly as before:
  // disables the aimer, which re-zeroes to the vehicle's physical nose
  // (rotary angle 0 == base_link +X), correct because the nose leads.
  // When reversing, the nose is trailing, so re-zeroing to it would point the
  // sensor turret away from the direction of travel. The rotary_aimer node
  // itself (a separate package, out of scope for this fix) has no
  // direction-aware zero target — only a hardcoded 0.0. Rather than touching
  // that node, we leave the aimer ENABLED in this case: its own tf_pedestrian
  // light search is already TF/pose-based (not heading-hardcoded, see
  // APPROACH-phase comments in onTimer), so it keeps correctly tracking the
  // nearest light regardless of travel direction instead of snapping to a
  // wrong fixed angle.
  void reZeroAimerDirectionAware();

  // rotate_body_while_driving=false, on green: disable the aimer (its ramp brings the body to the
  // front while ego still stands) and return true once the aim command has been at 0 for
  // rezero_before_go_settle_sec (or after rezero_before_go_timeout_sec).  False = keep HOLD.
  bool bodyAtFrontBeforeGo(const rclcpp::Time & now);
  void cancelRezeroBeforeGo();

  // Green latch (see green_latch_sec).  armGreenLatch() when the interlock allows crossing;
  // greenLatched() once per tick, after updateLightInterlock(): true while it holds, and it
  // clears itself on a valid red, on green blinking, or when green_latch_sec has run out.
  void armGreenLatch(const rclcpp::Time & now);
  bool greenLatched(const rclcpp::Time & now);
  void clearGreenLatch();
  // One tick of rhythmic-blink tracking on interlock_.status_now; true = blinking.
  bool updateBlink(const rclcpp::Time & now);
  // Once per tick: body yaw rate from TF + aim command rate -> body_last_moving_.
  void updateBodyMotion(const rclcpp::Time & now);
  // Body turning now or within body_settle_sec (false without the body TF).
  bool bodyUnsettled(const rclcpp::Time & now) const;

  // aim_only_if_light_unseen: update aim_needed_ from the interlock (once per WAIT_GREEN tick,
  // after updateLightInterlock()); resetAimNeed() starts over (new wait at the pre).
  void updateAimNeed(const rclcpp::Time & now);
  void resetAimNeed();

  // Publish gate command for active_crossing_id_ (ROAD lanelet).
  void publishGate(uint8_t command);

  // Publish gate command for active_pre_id_ (PRE lanelet). No-op if active_pre_id_ is nullopt.
  void publishGatePre(uint8_t command);

  // Publish FSM state debug.
  void publishFsmState();

  // Publish active_light_ids_ for the active crossing (empty when idle).
  void publishTargetLight();
  // active_light_ids_ as "1471,1490" for logs.
  std::string lightIdsText() const;

  // The tf_pedestrian way ids paired with `crossing_id` for the given direction of travel,
  // read from the crossing's forward_pedestrian_tf / reverse_pedestrian_tf tag.
  // Lights of one tag of the crossing (key = forward_pedestrian_tf / reverse_pedestrian_tf),
  // with their map position (nullopt: not a tf_pedestrian way).
  std::vector<direction::TaggedLight> taggedLights(lanelet::Id crossing_id, const char * key) const;
  // Lock the episode's light(s) at arming: the tag for the side ego crosses from (route
  // orientation of the crossing), see direction::selectLights().
  void selectEpisodeLights();

  // Transition helper: change state and log.
  void transitionTo(FsmState new_state);

  // One FSM tick of the green-light interlock (interlock.plan.md); updates interlock_.
  // `where` (state name) only prefixes the log.
  void updateLightInterlock(const char * where);
  // True when ego's base_link is inside lanelet `id`.
  bool egoOnLanelet(lanelet::Id id) const;
  // On the pre: base_link OR the leading bumper on it (front in forward gear, rear in reverse).
  // A robot standing at the seam into the pre (bumper in, base_link not yet) is at the pre --
  // the road_crossing stop zone holds it there rather than creeping it the last decimetres.
  // The crossing itself stays base_link only.
  bool egoOnPre(lanelet::Id id) const;
  double base_link_to_front_m_{0.0};
  double base_link_to_rear_m_{0.0};
  // Centerline of a route lanelet in TRAVEL order (the route's own orientation: a lanelet the
  // route takes against its drawing direction comes back inverted), nullopt if unknown.
  std::optional<direction::Polyline> routedCenterline(lanelet::Id id) const;
  // Ego's base_link / leading bumper (by gear) as plain points.
  direction::Point2 egoPoint() const;
  double egoYaw() const;
  // Ego moves along the route's travel order on its current route lanelet (nullopt: unknown,
  // e.g. standing still or not on the route).  False = backing up along the route (retrace).
  std::optional<bool> egoTravelsInRouteOrder() const;
  // True when ego is before lanelet `id` (on the travel-direction side) by more than margin.
  bool egoUpstreamOf(lanelet::Id id, double margin) const;
  // The route lanelet right after the active crossing, if it is a pre_road_crossing.
  std::optional<lanelet::Id> nextPreAfterCrossing() const;
  static const char * lightStatusName(LightStatus status);

  // Walk N hops from cur_lanelet via getNextLanelets, check attribute.
  bool hasTaggedLaneletWithinHops(
    const lanelet::ConstLanelet & cur, const std::string & attribute_key, int hops,
    lanelet::Id * found_id = nullptr) const;

  /** True jika lanelet crossing aktif (atau pre) punya tag bernilai "true". */
  bool crossingHasTag(const std::string & key) const;

  // Reset episode state for next crossing.
  void resetEpisode();
};

}  // namespace autoware::road_crossing_fsm

#endif  // AUTOWARE__ROAD_CROSSING_FSM__ROAD_CROSSING_FSM_NODE_HPP_
