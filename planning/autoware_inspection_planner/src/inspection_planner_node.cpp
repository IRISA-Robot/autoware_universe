// Copyright 2026 azzamwildan462
// SPDX-License-Identifier: Apache-2.0
//
// Drives the robot along with the drone. For a target it plans the whole flight (climb, way over,
// inspection) and the path of the robot under it, then lets the robot go only as far along that
// path as the drone has come. The wheels do not start for a stop nearer than 0.2 m (inspection set
// in pid.param.yaml), so the trajectory runs a little beyond the place of the moment and the robot
// is stopped by its speed. If
// this node dies the scenario selector sets the speed to zero.

#include "autoware/inspection_planner/cable_path.hpp"
#include "autoware/inspection_planner/transfer.hpp"
#include "autoware/inspection_planner/trail.hpp"
#include "autoware/inspection_planner/maps.hpp"
#include "autoware/inspection_planner/obstacles.hpp"
#include "autoware/inspection_planner/target_area.hpp"
#include "autoware/inspection_planner/projection_path.hpp"

#include <map>
#include <autoware/freespace_planning_algorithms/astar_search.hpp>
#include <autoware/planning_factor_interface/planning_factor_interface.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_follow_manager_msgs/msg/drone_status.hpp>
#include <autoware_follow_manager_msgs/srv/drone_command.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <cstdio>
#include <fstream>
#include <future>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace autoware::inspection_planner
{
using autoware_adapi_v1_msgs::msg::OperationModeState;
using autoware_follow_manager_msgs::msg::DroneStatus;
using autoware_follow_manager_msgs::srv::DroneCommand;
using autoware_planning_msgs::msg::Trajectory;
using autoware_planning_msgs::msg::TrajectoryPoint;

namespace
{
constexpr double SPACING = 0.1;  // of the points of a trajectory [m]

double now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

template <class T>
void read(std::ifstream & in, T * to, const size_t n)
{
  if (!in.read(reinterpret_cast<char *>(to), static_cast<std::streamsize>(n * sizeof(T)))) {
    throw std::runtime_error("map file too short");
  }
}
}  // namespace

class InspectionPlannerNode : public rclcpp::Node
{
  struct Pose
  {
    double x, y, yaw;
  };
  struct Point  // of the path of the robot
  {
    double x, y, yaw;
    int k;     // allowed once the drone has reached this sample of the flight
    double s;  // [m] from the beginning of its leg
  };
  struct Leg  // one gear
  {
    int gear;
    std::vector<Point> points;
  };
  struct Plan
  {
    std::string target;
    std::string piece;    // flight file: the target, or the part of a tour
    double skip{0.0};     // [m] of it that were inspected before
    std::vector<cable::Drone> flight;
    std::vector<double> s;  // [m] along the flight
    std::vector<Leg> legs;
    std::string problem;
    bool refused{false};  // no way inside the area of the target: once more would only take as long again
    std::vector<double> goal;
    double offset{0.0};  // [m] of the whole flight that lie before this one
    double from{0.0};    // [m] of this one already flown
    double begin{0.0};   // [m] of this one until the inspection begins
    bool new_flight{true};
    double late{0.0};    // [m] of the inspection after which the robot is inside the small area of the target
    double climb_s{-1.0};  // [m] where the climb from the pad ends; < 0: no climb in this one
    std::string kind{"normal"};  // 2026-12-30 for the display: normal / loose / way around A* / way around grid
    std::string kind_why;
    struct Piece  // of a tour: the part flown now and those joined to it already
    {
      size_t part;
      double begin, end;  // [m] of this flight: where its inspection begins, where it ends
    };
    std::vector<Piece> pieces;
  };

public:
  InspectionPlannerNode() : Node("inspection_planner")
  {
    const auto get = [this](const char * name, double & v) { v = declare_parameter<double>(name, v); };
    get("v_max", v_max_);
    get("v_min", v_min_);
    get("accel", accel_);
    get("kp", kp_);
    get("run_out", run_out_);
    get("drone_timeout", drone_timeout_);
    get("odom_timeout", odom_timeout_);
    get("drone_off_flight", drone_off_);
    drone_off_stop_ = declare_parameter<bool>("drone_off_stop", false);
    get("robot_off_path", robot_off_);
    get("hover_behind", hover_behind_);
    get("resume_behind", resume_behind_);
    get("cable_min", cable_min_);
    use_obstacles_ = declare_parameter<bool>("use_obstacles", true);
    flights_from_file_ = declare_parameter<bool>("flights_from_file", true);
    parts_ahead_ = declare_parameter<int>("parts_ahead", 2);
    check_under_flight_ = declare_parameter<bool>("check_under_flight", false);
    check_cable_obstacles_ = declare_parameter<bool>("check_cable_obstacles", false);
    hover_only_for_obstacles_ = declare_parameter<bool>("hover_only_for_obstacles", true);
    auto_hover_ = declare_parameter<bool>("auto_hover", false);
    // The tightest the robot can turn, for the plans (cable::Param: `turn` rad per `step` m at full lock).
    const double radius = declare_parameter<double>("min_turn_radius", robot_param_.step / robot_param_.turn);
    if (!(radius >= 0.3 && radius <= 10.0)) throw std::invalid_argument("min_turn_radius out of 0.3..10 m");
    robot_param_.turn = robot_param_.step / radius;
    // Fewer K-turns: the cheap-gear second search off (w_gear_low = w_gear), longer legs.
    robot_param_.w_gear_low = declare_parameter<double>("w_gear_low", robot_param_.w_gear_low);
    robot_param_.min_leg = declare_parameter<int>("min_leg_steps", robot_param_.min_leg);
    // 2026-12-30 (operator): no farthest distance robot-drone, no margin of the body to the edge
    robot_param_.straight = declare_parameter<bool>("straight_beams", true);
    // the line from the roller (low, at the rear) to the drone is kept off the robot's own body
    robot_param_.los = declare_parameter<bool>("los", false);
    robot_param_.los_like = declare_parameter<double>("los_like", robot_param_.los_like);
    robot_param_.w_los = declare_parameter<double>("los_cost", robot_param_.w_los);
    robot_param_.w_los_out = declare_parameter<double>("los_cost_out", robot_param_.w_los_out);
    robot_param_.lag_most = declare_parameter<double>("lag_most", 10.0);
    const double gear = declare_parameter<double>("los_gear_cost", 8.0), sharp = declare_parameter<double>("los_sharp_cost", 30.0);
    if (robot_param_.los) {  // to turn the roller to the drone it goes forward and back with slight bends, not round in a K-turn
      robot_param_.w_gear = robot_param_.w_gear_low = trail_param_.w_gear = gear;
      robot_param_.w_sharp = sharp;
      robot_param_.beam = std::max(robot_param_.beam, 250.0);
    }
    robot_param_.reach_check = declare_parameter<bool>("reach_check", false);
    robot_param_.body_min = declare_parameter<double>("body_min", 0.0);
    // 2026-12-30 (user): the robot may come as near the drone as it likes / the cable as near things as it likes
    if (!declare_parameter<bool>("drone_min_check", true)) robot_param_.drone_min = -1e9;
    if (!declare_parameter<bool>("cable_never_check", true)) robot_param_.cable_never = -1e9;
    replan_off_path_ = declare_parameter<bool>("replan_off_path", true);
    replan_on_obstacle_ = declare_parameter<bool>("replan_on_obstacle", false);
    replan_stuck_s_ = declare_parameter<double>("replan_stuck_s", 3.0);
    // Ways around for the robot alone (the drone keeps its flight): Hybrid A* as in the stuck recovery.
    astar_.use = declare_parameter<bool>("astar_detour.enable", true);
    astar_.wait = declare_parameter<double>("astar_detour.wait", 1.5);
    astar_.again = declare_parameter<double>("astar_detour.again", 1.0);
    astar_.goal_ahead = declare_parameter<double>("astar_detour.goal_ahead", 2.0);
    astar_.goal_reach = declare_parameter<double>("astar_detour.goal_reach", 10.0);
    astar_.max_cusps = declare_parameter<int>("astar_detour.max_cusps", 2);
    astar_.margin = declare_parameter<double>("astar_detour.margin", 0.1);
    astar_.min_leg = declare_parameter<double>("astar_detour.min_leg", 1.5);
    astar_.time_limit = declare_parameter<double>("astar_detour.time_limit_ms", 1500.0);
    astar_.lateral = declare_parameter<double>("astar_detour.goal_lateral", 0.25);
    astar_.longitudinal = declare_parameter<double>("astar_detour.goal_longitudinal", 0.5);
    astar_.angle = declare_parameter<double>("astar_detour.goal_angle_deg", 30.0);
    astar_.cable_fallback = declare_parameter<bool>("astar_detour.cable_fallback", false);
    astar_.radius = radius;
    RCLCPP_INFO(get_logger(), "plans with a turning radius of %.2f m", radius);
    get("cloud_timeout", cloud_timeout_);
    get("obstacle_body", obstacle_body_);
    get("obstacle_cable", obstacle_cable_);
    get("obstacle_stop", obstacle_stop_);
    obstacle_body_rear_ = declare_parameter<double>("obstacle_body_rear", 0.3);
    get("obstacle_look", obstacle_look_);
    get("obstacle_wait", obstacle_wait_);
    get("obstacle_again", obstacle_again_);
    // The drone flies a way of its own (an interruption, back to the main path): planned again from
    // where it is after this long beside the flight, while it flies on (no hover). 0: off.
    follow_again_s_ = declare_parameter<double>("follow_again_s", 3.0);
    // No proper plan: a loose one (only the body in the area) instead of none. 2026-12-30.
    loose_plan_ = declare_parameter<bool>("loose_plan", true);
    always_loose_ = declare_parameter<bool>("always_loose", true);
    obstacle_ignore_rear_ = declare_parameter<bool>("obstacle_ignore_rear", true);
    cable_ignore_ = declare_parameter<double>("cable_ignore", 0.8);
    no_wait_start_ = declare_parameter<bool>("no_wait_start", true);
    plan_time_limit_ = declare_parameter<double>("plan_time_limit", 5.0);
    plan_time_limit_ahead_ = declare_parameter<double>("plan_time_limit_ahead", 60.0);
    // 2026-12-30: how the drone is found on its flight again (were fixed: 1.0 / 2.0 / 0.4 / 15 / 0.6 / 0.15 / 0.7)
    follow_ahead_ = declare_parameter<double>("follow_ahead", 1.5);
    rejoin_after_s_ = declare_parameter<double>("rejoin_after_s", 1.0);
    rejoin_radius_ = declare_parameter<double>("rejoin_radius", 1.0);
    rejoin_reach_ = declare_parameter<double>("rejoin_reach", 30.0);
    rejoin_reach_rate_ = declare_parameter<double>("rejoin_reach_rate", 1.0);
    rejoin_min_move_ = declare_parameter<double>("rejoin_min_move", 0.10);
    rejoin_direction_ = declare_parameter<double>("rejoin_direction", 0.3);
    follow_lead_ = declare_parameter<double>("follow_lead", 0.0);
    // An interruption: while its target is inspected the robot stays in the small area of that target
    // (polygon_target.json in data_dir); on the way there and back the whole area is free.
    use_target_areas_ = declare_parameter<bool>("target_areas", true);
    // The drone on its way to a target (take off, interruption, back): the robot follows where it really is
    trail_ = declare_parameter<bool>("trail", true);
    get("wrap_go", wrap_go_);
    get("trail_again_off", again_off_);
    get("trail_again_far", again_far_);
    get("trail_again_s", again_s_);
    get("wrap_most", wrap_most_);
    use_stands_ = declare_parameter<bool>("stand_at_targets", true);
    nose_cost_ = declare_parameter<double>("nose_cost", 120.0);
    get("trail_distance", trail_param_.distance);
    get("trail_speed", trail_speed_);
    get("trail_every", trail_every_);
    get("trail_ahead", trail_ahead_);
    stop_outside_area_ = declare_parameter<bool>("stop_outside_area", false);
    get("target_area_late", area_late_);
    get("target_area_approach", area_approach_);
    get("target_area_out", area_out_);
    buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_);
    sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "~/input/pointcloud", rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { on_cloud(*m); });
    sub_objects_ = create_subscription<autoware_perception_msgs::msg::PredictedObjects>(
      "~/input/objects", 1,
      [this](const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr m) { objects_ = m; });
    dir_ = declare_parameter<std::string>("data_dir", "");
    declare_parameter<std::string>("save_maps_to", "");
    if (use_target_areas_) {
      load_pillars();
      load_stands();
      load_noses();
      areas_ = cable::load_target_areas(dir_ + "/polygon_target.json");
      RCLCPP_INFO(get_logger(), "%zu targets with a small area of their own", areas_.size());
    }
    const auto once = rclcpp::QoS{1}.transient_local();
    const bool from_dir = declare_parameter<bool>("maps_from_data_dir", false);
    sub_vector_map_ = create_subscription<autoware_map_msgs::msg::LaneletMapBin>(
      "~/input/vector_map", once,
      [this, from_dir](const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr m) {
        on_vector_map(*m);
        if (!from_dir) make_maps();
      });
    if (from_dir) {
      load_maps();
    } else {
      sub_cloud_map_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "~/input/pointcloud_map", once,
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { on_cloud_map(*m); });
    }

    const auto latched = rclcpp::QoS{1}.transient_local();
    pub_trajectory_ = create_publisher<Trajectory>("~/output/trajectory", 1);
    pub_active_ = create_publisher<std_msgs::msg::Bool>("~/output/active", latched);
    pub_flight_ = create_publisher<nav_msgs::msg::Path>("~/output/flight", latched);
    pub_path_ = create_publisher<nav_msgs::msg::Path>("~/output/path", latched);
    pub_area_ = create_publisher<nav_msgs::msg::Path>("~/output/target_area", latched);
    pub_status_ = create_publisher<std_msgs::msg::String>("~/output/status", 1);
    pub_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/output/markers", 1);
    factor_ = std::make_unique<planning_factor_interface::PlanningFactorInterface>(
      this, "inspection_planner");
    pub_command_ = create_publisher<std_msgs::msg::String>("/follow/drone_last_command", latched);
    cli_drone_ = create_client<DroneCommand>("~/service/drone_command");
    // The operator: the way of the robot again (A* back onto its path, as when it left it). The
    // flight of the drone stays as it is, nothing is sent to the drone.
    srv_replan_ = create_service<std_srvs::srv::Trigger>(
      "~/service/replan", [this](
                            const std_srvs::srv::Trigger::Request::SharedPtr,
                            std_srvs::srv::Trigger::Response::SharedPtr r) {
        if (target_.empty()) {
          r->success = false;
          r->message = "no target: nothing to plan again";
        } else if (trailing_) {
          t_trail_ = t_join_ = -1e9;
          r->success = true;
          r->message = "the robot follows the drone, planned again at once";
        } else if (pending_.valid() || detour_) {
          r->success = false;
          r->message = "it is planning already";
        } else if (!plan_ || leg_ >= plan_->legs.size()) {
          r->success = false;
          r->message = "no path of the robot to plan again (planning, or at its end)";
        } else {
          RCLCPP_WARN(get_logger(), "%s: the way of the robot again, asked by the operator", target_.c_str());
          manual_detour_ = true;
          r->success = true;
          r->message = "the way of the robot is planned again (the drone flies on as it is)";
        }
      });

    sub_target_ = create_subscription<std_msgs::msg::String>(
      "~/input/target", 1, [this](const std_msgs::msg::String::ConstSharedPtr m) { on_target(m->data); });
    sub_odometry_ = create_subscription<nav_msgs::msg::Odometry>(
      "~/input/odometry", 1, [this](const nav_msgs::msg::Odometry::ConstSharedPtr m) {
        const auto & p = m->pose.pose;
        if (!std::isfinite(p.position.x + p.position.y + yaw_of(p.orientation))) return;
        robot_ = Pose{p.position.x, p.position.y, yaw_of(p.orientation)};
        robot_z_ = p.position.z;
        ground_z_ = ground_z();
        robot_v_ = m->twist.twist.linear.x;
        ego_pose_ = p;
        t_robot_ = now_s();
      });
    sub_drone_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "~/input/drone_pose", 1, [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
        const auto & p = m->pose.position;
        if (m->header.frame_id != "map" || !std::isfinite(p.x + p.y + p.z) || not_in_map_) return;
        drone_ = cable::Drone{p.x, p.y, p.z, 0.3};
        if (now_s() - t_mark_ > 1.0) {
          drone_before_ = drone_mark_;
          drone_mark_ = *drone_;
          t_mark_ = now_s();
        }
        if (distance(*drone_, drone_rest_) > 0.05) {
          drone_rest_ = *drone_;
          t_rest_ = now_s();
        }
        // It flew on while its position was not known: it is farther along its flight now.
        if (inspects() && now_s() - t_drone_ > 1.0) unseen_ = std::min(unseen_ + 0.35 * (now_s() - t_drone_), 10.0);
        t_drone_ = now_s();
      });
    sub_status_ = create_subscription<DroneStatus>(
      "~/input/drone_status", 1,
      [this](const DroneStatus::ConstSharedPtr m) {
        drone_state_ = m->connected ? m->state : 0;
        if (!m->connected) return;   // what it said last still counts
        // ERROR_DRONE in udp_link/include/messages.hpp
        const auto has = [&m](const uint16_t e) {
          return std::find(m->errors.begin(), m->errors.end(), e) != m->errors.end();
        };
        cable_stuck_ = has(4);
        not_in_map_ = has(1) || has(3);
      });
    sub_mode_ = create_subscription<OperationModeState>(
      "~/input/operation_mode", latched, [this](const OperationModeState::ConstSharedPtr m) {
        auto_ = m->mode == OperationModeState::AUTONOMOUS && m->is_autoware_control_enabled;
      });
    // There while an inspection is under way: after a crash the new process finds it.
    const char * domain = std::getenv("ROS_DOMAIN_ID");
    marker_ = "/tmp/inspection_planner_" + std::to_string(getuid()) + "_" + (domain ? domain : "0");
    struct stat mark{};
    if (stat(marker_.c_str(), &mark) == 0 && std::time(nullptr) - mark.st_mtime > 15) std::remove(marker_.c_str());
    if (std::ifstream(marker_).good()) {
      RCLCPP_ERROR(get_logger(), "restarted in the middle of an inspection: robot stands, drone has to hover");
      stray_ = true;
      failed_ = "restarted in the middle of an inspection, send the target again";
      set_active(true);
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { on_timer(); });
  }

private:
  // ---------------------------------------------------------------- maps and flights
  /// Area and directions: the lanelets with inspection_area=yes, all together.
  void on_vector_map(const autoware_map_msgs::msg::LaneletMapBin & m)
  {
    auto map = std::make_shared<lanelet::LaneletMap>();
    lanelet::utils::conversion::fromBinMsg(m, map);
    all_lanes_.clear();
    for (const auto & l : map->laneletLayer) {
      if (std::string(l.attributeOr("inspection_area", "no")) != "yes") continue;
      cable::Lane q;
      for (const auto & p : l.leftBound()) q.left.push_back({p.x(), p.y(), p.z()});
      for (const auto & p : l.rightBound()) q.right.push_back({p.x(), p.y(), p.z()});
      q.direction = std::string(l.attributeOr("inspection_direction", "yes")) != "no";
      if (q.left.size() > 1 && q.right.size() > 1) all_lanes_.push_back(std::move(q));
    }
  }

  /// Height of the lanelets around the robot. Its own z would come back to it in the simulator, which
  /// takes the height of the robot from the trajectory: with the error of the pose it drifts away.
  double ground_z() const
  {
    double sum = 0.0;
    double weight = 0.0;
    for (const auto & l : all_lanes_) {
      for (const auto * line : {&l.left, &l.right}) {
        for (const auto & p : *line) {
          const double d2 = std::pow(p[0] - robot_->x, 2) + std::pow(p[1] - robot_->y, 2);
          if (d2 > 9.0) continue;
          sum += p[2] / (d2 + 0.1);
          weight += 1.0 / (d2 + 0.1);
        }
      }
    }
    return weight > 0.0 ? sum / weight : robot_z_;
  }

  void on_cloud_map(const sensor_msgs::msg::PointCloud2 & m)
  {
    cloud_map_.clear();
    cloud_map_.reserve(size_t(m.width) * m.height);
    sensor_msgs::PointCloud2ConstIterator<float> x(m, "x"), y(m, "y"), z(m, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      if (std::isfinite(*x + *y + *z)) cloud_map_.push_back({*x, *y, *z});
    }
    make_maps();
  }

  void make_maps()
  {
    if (all_lanes_.empty() || cloud_map_.empty()) return;
    if (pending_.valid() || !target_.empty() || ahead_.valid() || !dropped_.empty()) {
      RCLCPP_WARN(get_logger(), "new map during an inspection: not used");
      return;
    }
    const double t = now_s();
    try {
      auto m = cable::Maps::make(all_lanes_, cloud_map_);
      floor_ = std::move(m.floor);
      known_ = std::move(m.known);
      space_ = std::move(m.space);
      lanes_ = std::move(m.lanes);
      have_maps_ = true;
      RCLCPP_INFO(
        get_logger(), "area of %zu lanelets: %.1f m2, made in %.1f s", all_lanes_.size(), m.area, now_s() - t);
      if (m.parts > 1) RCLCPP_WARN(get_logger(), "the lanelets are %d separate areas, only the largest is used", m.parts);
      save_maps();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "maps: %s", e.what());
    }
    cloud_map_ = {};
  }

  /// For the tools that calculate all paths beforehand.
  void save_maps() const
  {
    const auto dir = get_parameter("save_maps_to").as_string();
    if (dir.empty()) return;
    const auto write = [](std::ofstream & f, const auto * p, const size_t n) {
      f.write(reinterpret_cast<const char *>(p), n * sizeof(*p));
    };
    const auto save = [&](const char * name, const auto & g) {
      std::ofstream f(dir + "/" + name, std::ios::binary);
      const double h[3] = {g.x0, g.y0, g.res};
      const int32_t n[2] = {g.nx, g.ny};
      write(f, h, 3);
      write(f, n, 2);
      write(f, g.d.data(), g.d.size());
      if (!f) RCLCPP_ERROR(get_logger(), "can not write %s", name);
    };
    save("lantai.bin", floor_);
    save("dikenal.bin", known_);
    save("arah.bin", lanes_);
    std::ofstream f(dir + "/ruang.bin", std::ios::binary);
    const double h[4] = {space_.x0, space_.y0, space_.z0, space_.res};
    const int32_t n[3] = {space_.nx, space_.ny, space_.nz};
    write(f, h, 4);
    write(f, n, 3);
    write(f, space_.d.data(), space_.d.size());
  }

  /// Instead of the maps of Autoware: made before by the tools, e.g. from a polygon.
  void load_maps()
  {
    double h[4];
    int32_t m[3];
    std::ifstream k(dir_ + "/dikenal.bin", std::ios::binary);
    if (!k) throw std::runtime_error("no dikenal.bin in data_dir '" + dir_ + "'");
    read(k, h, 3);
    read(k, m, 2);
    known_ = {h[0], h[1], h[2], m[0], m[1], std::vector<float>(size_t(m[0]) * m[1])};
    read(k, known_.d.data(), known_.d.size());
    lanes_ = cable::Lanes::load(dir_ + "/arah.bin");  // none: no direction is liked better
    std::ifstream f(dir_ + "/lantai.bin", std::ios::binary);
    std::ifstream s(dir_ + "/ruang.bin", std::ios::binary);
    if (!f || !s) throw std::runtime_error("no lantai.bin / ruang.bin in data_dir '" + dir_ + "'");
    read(f, h, 3);
    read(f, m, 2);
    floor_ = {h[0], h[1], h[2], m[0], m[1], std::vector<float>(size_t(m[0]) * m[1])};
    read(f, floor_.d.data(), floor_.d.size());
    read(s, h, 4);
    read(s, m, 3);
    space_ = {h[0], h[1], h[2], h[3], m[0], m[1], m[2], std::vector<float>(size_t(m[0]) * m[1] * m[2])};
    read(s, space_.d.data(), space_.d.size());
    have_maps_ = true;
  }

  std::vector<cable::Drone> load_flight(const std::string & target) const
  {
    if (target.empty() || target.find_first_not_of(
          "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") != std::string::npos) {
      throw std::runtime_error("bad name of a target");
    }
    std::ifstream in(dir_ + "/" + target + ".txt");
    if (!in) throw std::runtime_error("no flight for this target");
    std::vector<cable::Drone> out;
    for (std::string line; std::getline(in, line);) {
      cable::Drone d{};
      double yaw = 0.0;
      if (!(std::istringstream(line) >> d.x >> d.y >> d.z >> yaw >> d.v) || !(d.v > 0.0)) {
        throw std::runtime_error("bad line in the flight");
      }
      // Along a beam the robot may be on either side; at a pillar or wall it belongs in front.
      // On the way home it is below the drone.
      d.over = target == "pulang";
      d.out = d.over || target.rfind("balok", 0) == 0 ? NAN : yaw;
      if (out.empty() || distance(out.back(), d) >= 0.25) out.push_back(d);
    }
    if (out.size() < 2) throw std::runtime_error("flight too short");
    free_side(target, out);
    return out;
  }

  struct Recorded
  {
    std::vector<cable::Drone> flight;
    size_t begin{0};  // first sample of the inspection
    std::vector<cable::Drone> next;  // the first metres after it
  };

  /// The flight of a part of a tour with the way to it, as the drone has it too: TOUR.terbang, lines
  /// "PART x y z v out inspects". Empty if there is none: then the way is calculated here.
  Recorded load_recorded(const std::string & tour, const std::string & piece) const
  {
    Recorded r;
    if (!flights_from_file_ || tour == piece) return r;
    std::ifstream in(dir_ + "/" + tour + ".terbang");
    bool inspects = false;
    double after = 0.0;
    for (std::string line; after < 20.0 && std::getline(in, line);) {
      std::istringstream l(line);
      std::string name, out;
      cable::Drone d{};
      int i = 0;
      if (!(l >> name >> d.x >> d.y >> d.z >> d.v >> out >> i) || !(d.v > 0.0)) {
        throw std::runtime_error("bad line in " + tour + ".terbang");
      }
      if (name != piece && r.flight.empty()) continue;
      d.out = std::strtod(out.c_str(), nullptr);  // may be nan
      if (name != piece) {
        if (!r.next.empty()) after += distance(r.next.back(), d);
        r.next.push_back(d);
        continue;
      }
      if (i && !inspects) {
        inspects = true;
        r.begin = r.flight.size();
      }
      r.flight.push_back(d);
    }
    if (!r.flight.empty() && (!inspects || r.flight.size() < 2)) throw std::runtime_error("no inspection in " + tour + ".terbang");
    free_side(piece, r.flight);
    return r;
  }

  /// Straight from the drone to the beginning of a recorded flight, if that is near and free.
  bool lead_in(const cable::Drone & from, const cable::Drone & to, const cable::Grid3 & space, std::vector<cable::Drone> & out) const
  {
    const double d = distance(from, to);
    if (d > 3.5) return false;
    const int n = static_cast<int>(d / 0.25);
    for (int i = 0; i < n; ++i) {
      const double t = static_cast<double>(i) / n;
      const cable::Drone q{from.x + t * (to.x - from.x), from.y + t * (to.y - from.y), from.z + t * (to.z - from.z), 0.3};
      if (d > 0.5 && space.at(q.x, q.y, q.z) < 0.4) return false;
      out.push_back(q);
    }
    return true;
  }

  /// The flight from [m] on, never less than its last two samples.
  static std::vector<cable::Drone> without_beginning(const std::vector<cable::Drone> & f, const double from)
  {
    size_t i = 0;
    for (double s = 0.0; i + 2 < f.size(); ++i) {
      s += distance(f[i], f[i + 1]);
      if (s > from) break;
    }
    return {f.begin() + i, f.end()};
  }

  // ---------------------------------------------------------------- tour: TARGET.urutan names its parts, in order
  /// Reads the tour if the target is one. One that was broken off goes on, unless the drone has landed since.
  void begin_tour(const std::string & target)
  {
    std::vector<std::string> parts;
    std::ifstream in(dir_ + "/" + target + ".urutan");
    for (std::string l; in >> l;) parts.push_back(l);
    if (parts.empty()) return;  // any other target: the tour waits
    constexpr uint16_t TAKE_OFF = 3;
    if (target != tour_ || parts != parts_ || part_ >= parts.size() || drone_state_ < TAKE_OFF) {
      part_ = 0;
      part_skip_ = 0.0;
    }
    tour_ = target;
    parts_ = parts;
    RCLCPP_INFO(
      get_logger(), "%s: part %zu of %zu (%s) from %.1f m", target.c_str(), part_ + 1, parts_.size(),
      parts_[part_].c_str(), part_skip_);
  }

  bool on_tour() const { return !tour_.empty() && target_ == tour_ && part_ < parts_.size(); }

  /// What is left of this part is flown later: from half a metre before the place where the drone is now.
  void remember_tour()
  {
    if (!on_tour() || !plan_ || trailing_) return;  // following: what is left is known already
    double all = 0.0;
    const auto f = load_flight(plan_->piece);
    for (size_t i = 1; i < f.size(); ++i) all += distance(f[i - 1], f[i]);
    part_skip_ = std::max({0.0, plan_->skip, all - (part_end() - drone_s_) - 0.5});
  }

  /// At the end of a part: the next one. False: that was the last.
  bool next_part()
  {
    if (!on_tour()) return false;
    part_skip_ = 0.0;
    if (++part_ >= parts_.size()) return false;
    RCLCPP_INFO(get_logger(), "%s: part %zu of %zu, %s", tour_.c_str(), part_ + 1, parts_.size(), parts_[part_].c_str());
    plan_.reset();
    drop_ahead();
    moving_ = held_ = false;
    between_ = true;
    t_target_ = now_s();
    return true;
  }

  /// [m] of the flight where the part that is flown now ends.
  double part_end() const { return plan_->pieces.empty() ? plan_->s.back() : plan_->pieces.front().end; }

  // ---------------------------------------------------------------- the parts after this one, planned while it is flown
  /// Parts of the tour that are still to come but not joined to the plan.
  bool more_parts() const
  {
    return on_tour() && plan_ && !plan_->pieces.empty() && plan_->pieces.back().part + 1 < parts_.size();
  }

  /// Not waited for: the destructor of a future of std::async would stop everything until it is ready.
  void drop_ahead()
  {
    if (ahead_.valid()) dropped_.push_back(std::move(ahead_));
    ahead_ = {};
    ahead_bad_ = false;
  }

  Pose end_of_path() const
  {
    if (plan_->legs.empty()) return *robot_;
    const auto & q = plan_->legs.back().points.back();
    return {q.x, q.y, q.yaw};
  }

  /// The drone flies the parts of a tour without a stop: the next ones are planned from where robot and drone
  /// will be, and joined to the plan. Only with ways around by A*, which keep the rest of the plan as it is.
  void plan_ahead()
  {
    constexpr auto NOW = std::chrono::seconds(0);
    dropped_.erase(
      std::remove_if(
        dropped_.begin(), dropped_.end(),
        [&](const std::future<Plan> & f) { return f.wait_for(NOW) == std::future_status::ready; }),
      dropped_.end());
    if (!plan_ || pending_.valid()) return;  // a way around: it brings its own copy of the plan
    if (ahead_.valid()) {
      if (ahead_.wait_for(NOW) != std::future_status::ready) return;
      const auto p = ahead_.get();
      const auto e = end_of_path();
      if (!more_parts() || std::hypot(e.x - ahead_from_.x, e.y - ahead_from_.y) > 0.1 ||
          std::abs(std::remainder(e.yaw - ahead_from_.yaw, 2.0 * M_PI)) > 0.1) {
        return;  // the path ends elsewhere since: again
      }
      if (p.problem.empty()) {
        join(p);
      } else {
        ahead_bad_ = true;  // then from where they really are, at the end of this part
        RCLCPP_WARN(get_logger(), "%s: not planned ahead: %s", p.piece.c_str(), p.problem.c_str());
      }
      return;
    }
    if (
      ahead_bad_ || !more_parts() || !dropped_.empty() || !fresh_robot() || !astar_.use || astar_.cable_fallback ||
      static_cast<int>(plan_->pieces.size()) > parts_ahead_) {
      return;
    }
    ahead_from_ = end_of_path();
    t_ahead_ = now_s();
    ahead_ = std::async(
      std::launch::async, [this, n = target_, q = parts_[plan_->pieces.back().part + 1], r = ahead_from_,
                           d = plan_->flight.back()] { return make_plan(n, q, 0.0, r, d, floor_, space_, plan_time_limit_ahead_); });
  }

  void join(const Plan & p)
  {
    auto & a = *plan_;
    const int k = static_cast<int>(a.flight.size());
    const double s = a.s.back();
    a.flight.insert(a.flight.end(), p.flight.begin(), p.flight.end());
    for (const double v : p.s) a.s.push_back(s + v);
    a.pieces.push_back({a.pieces.back().part + 1, s + p.begin, a.s.back()});
    for (size_t i = 0; i < p.legs.size(); ++i) {
      auto l = p.legs[i];
      for (auto & q : l.points) q.k += k;
      // the same gear and still on it: no stop between the two
      if (i == 0 && leg_ < a.legs.size() && a.legs.back().gear == l.gear) {
        auto & to = a.legs.back().points;
        const double s0 = to.back().s;
        for (size_t j = 1; j < l.points.size(); ++j) {
          l.points[j].s += s0;
          to.push_back(l.points[j]);
        }
      } else {
        a.legs.push_back(std::move(l));
      }
    }
    RCLCPP_INFO(
      get_logger(), "%s: %s planned ahead in %.1f s, %.1f m before the drone gets there", target_.c_str(),
      p.piece.c_str(), now_s() - t_ahead_, s - drone_s_);
    if (!plan_->pieces.empty()) part_kind_[plan_->pieces.back().part] = {p.kind, p.kind_why};
    publish_paths(false);
  }

  /// The drone has come to the end of a part and flies on with the next one.
  void enter_next_piece()
  {
    auto & p = *plan_;
    if (p.pieces.size() < 2 || !auto_ || held_ || drone_s_ < p.pieces.front().end - 0.3) return;
    part_from_ = p.pieces.front().end;
    p.pieces.erase(p.pieces.begin());
    part_ = p.pieces.front().part;
    part_skip_ = 0.0;
    p.piece = parts_[part_];
    p.skip = 0.0;
    p.begin = p.pieces.front().begin;
    RCLCPP_INFO(get_logger(), "%s: part %zu of %zu, %s, without a stop", tour_.c_str(), part_ + 1, parts_.size(), p.piece.c_str());
    publish_paths(true);
  }

  static double distance(const cable::Drone & a, const cable::Drone & b)
  {
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
  }

  /// The small area of a target that is inspected by itself; none for the parts of a tour.
  const cable::Grid2 * area_of(const std::string & target, const std::string & piece) const
  {
    if (stands_.count(piece)) return nullptr;  // one place, not an area
    const auto a = target == piece ? areas_.find(target) : areas_.end();
    return a == areas_.end() ? nullptr : &a->second.edge;
  }

  /// [m] to its edge, negative outside, also far away from it.
  static double edge_at(const cable::Grid2 & g, const double x, const double y)
  {
    const bool out = x < g.x0 || y < g.y0 || x >= g.x0 + g.nx * g.res || y >= g.y0 + g.ny * g.res;
    return out ? -3.0 : static_cast<double>(g.at(x, y));
  }

  // ---------------------------------------------------------------- planning, in its own thread
  Plan make_plan(
    const std::string & target, const std::string & piece, const double skip, const Pose robot, const cable::Drone drone, const cable::Grid2 & floor,
    const cable::Grid3 & space, const double time_limit = 0.0) const
  {
    const double t_begin = cable::Planner::steady_now();
    Plan p;
    p.target = target;
    p.piece = piece;
    p.skip = skip;
    try {
      const auto whole = load_flight(piece);
      const auto inspection = without_beginning(whole, skip);
      constexpr double up = 2.8;  // over the robot
      auto from = drone;
      const cable::Param c = robot_param_;
      const bool above = std::hypot(
        drone.x - (robot.x - c.drum_back * std::cos(robot.yaw)),
        drone.y - (robot.y - c.drum_back * std::sin(robot.yaw))) < 0.7;
      if (above && drone.z < up - 0.25) {  // on its pad: straight up first
        for (double z = drone.z; z < up; z += 0.25) {
          p.flight.push_back({drone.x, drone.y, z, 0.3, NAN, true});
        }
        from.z = up;
      }
      const int climb = static_cast<int>(p.flight.size());
      const cable::Transit transit(floor, space, {}, &lanes_);
      cable::Planner planner(floor, space, c, &lanes_);
      back_inside(planner, robot);
      // 2026-12-30 (1a): the robot waits for this plan: not longer than time_limit, then the loose one
      if (time_limit > 0.0) planner.deadline = t_begin + time_limit;
      size_t begin = 0;
      auto & goal = p.goal;  // where the robot should end, only for some
      std::ifstream in(dir_ + "/" + piece + ".akhir");
      for (double v = 0.0; in >> v;) goal.push_back(v);
      const auto stand = stand_of(piece);
      if (!stand.empty()) goal = {stand[0], stand[1], stand[2], 1.0};
      const std::vector<double> start{robot.x, robot.y, robot.yaw};
      cable::Transfer t;
      const auto recorded = load_recorded(target, piece);
      planner.keep = area_of(target, piece);
      set_nose(planner, piece);
      planner.approach = area_approach_;
      double most = 1.5;  // [m] the robot may lag more than it likes (pilar7 to balok4_belakang needs 1.1: the drone passes pilar4, where the robot has no room)
      std::vector<cable::Drone> lead;
      const auto search = [&] {
        if (!recorded.flight.empty() && skip <= 0.0 && lead_in(from, recorded.flight.front(), space, lead)) {
          const size_t n = lead.size();
          lead.insert(lead.end(), recorded.flight.begin(), recorded.flight.end());
          t = cable::follow_flight(planner, lead, n + recorded.begin, start, goal, recorded.next);
          most = 2.0;  // the drone flies it anyway; body and cable keep their room, that is never given up
          RCLCPP_INFO(get_logger(), "%s: the flight of the file, %.2f m from the drone", piece.c_str(), distance(from, recorded.flight.front()));
          if (t.steps.empty()) {  // 2026-12-29: from where the robot stood it could not follow the file
            RCLCPP_WARN(get_logger(), "%s: the robot can not follow the flight of the file (%s), the way is calculated", piece.c_str(), t.why.c_str());
            most = 1.5;
            t = cable::make_transfer(transit, planner, from, inspection, start, goal);
          }
        } else if (
          !recorded.flight.empty() && skip <= 0.0 &&
          std::hypot(robot.x - recorded.flight.front().x, robot.y - recorded.flight.front().y) < 4.0) {
          // The drone is somewhere else (on the floor), but the robot stands where the file begins: the
          // drone comes to it. Only the flight of the file is searched. With the way there the first
          // distance robot-drone counted as "can not follow", whatever the path: always the loose plan.
          const auto & first = recorded.flight.front();
          for (const int way : cable::Transit::WAYS) {
            if (!(lead = transit.way(from, first, start, way)).empty()) break;
          }
          if (!lead.empty()) {
            lead.pop_back();
          } else {  // straight, 0.25 m apart
            const int n = std::max(1, static_cast<int>(distance(from, first) / 0.25));
            for (int i = 0; i < n; ++i) {
              const double u = static_cast<double>(i) / n;
              lead.push_back({from.x + u * (first.x - from.x), from.y + u * (first.y - from.y), from.z + u * (first.z - from.z), 0.3});
            }
          }
          const int n = static_cast<int>(lead.size());
          t = cable::follow_flight(planner, recorded.flight, recorded.begin, start, goal, recorded.next);
          most = 2.0;
          for (auto & e : t.steps) {
            if (e.k >= 0) e.k += n;
          }
          t.begin += n;
          t.flight.insert(t.flight.begin(), lead.begin(), lead.end());
          RCLCPP_INFO(
            get_logger(), "%s: the drone is %.1f m from where its file begins, it comes to the robot; then the flight of the file",
            piece.c_str(), distance(from, first));
        } else {
          if (!recorded.flight.empty() && skip <= 0.0) RCLCPP_WARN(get_logger(), "%s: the drone is not where its file begins, the way there is calculated", piece.c_str());
          t = cable::make_transfer(transit, planner, from, inspection, start, goal);
        }
        if (inspection.size() < whole.size() && (t.steps.empty() || t.bad > 1.0)) {
          RCLCPP_WARN(get_logger(), "%s: can not go on in the middle, this part again from its beginning", piece.c_str());
          p.skip = 0.0;
          t = cable::make_transfer(transit, planner, from, whole, start, goal);
        }
        if (most < 2.0 && !t.steps.empty() && !recorded.next.empty()) {  // the same, but ending where the next part can begin
          auto u = cable::follow_flight(planner, t.flight, t.begin, start, goal, recorded.next);
          if (!u.steps.empty() && u.bad <= 1.0) {
            u.way = t.way;
            t = std::move(u);
          }
        }
      };
      // 2026-12-30 loose_plan: when no proper plan is found, the flight of the drone (its own way
      // there + the inspection) and a path of the robot that only keeps its body in the area: no
      // cable, the drone up to loose_reach away, its small area not asked for. Never "no plan".
      const auto loose = [&](const std::string & reason) {
        RCLCPP_ERROR(get_logger(), "%s: %s -> LOOSE plan: the flight put on the floor, only the body in the area", piece.c_str(), reason.c_str());
        p.kind = "loose";
        p.kind_why = reason;
        cable::Transfer f;
        if (!recorded.flight.empty() && skip <= 0.0) {
          f.flight = recorded.flight;  // the file of the drone, from where it begins
          f.begin = recorded.begin;
          if (distance(from, f.flight.front()) > 0.3) {
            std::vector<cable::Drone> to;
            for (const int way : cable::Transit::WAYS) {
              if (!(to = transit.way(from, f.flight.front(), start, way)).empty()) break;
            }
            if (!to.empty()) to.pop_back();
            f.begin += to.size();
            f.flight.insert(f.flight.begin(), to.begin(), to.end());
          }
        } else {
          for (const int way : cable::Transit::WAYS) {
            if (!(f.flight = transit.way(from, inspection.front(), start, way)).empty()) break;
          }
          if (f.flight.empty()) {  // straight, 0.25 m apart
            const auto & b = inspection.front();
            const int n = std::max(1, static_cast<int>(distance(from, b) / 0.25));
            for (int i = 0; i <= n; ++i) {
              const double u = double(i) / n;
              f.flight.push_back({from.x + u * (b.x - from.x), from.y + u * (b.y - from.y), from.z + u * (b.z - from.z), b.v});
            }
          }
          f.begin = f.flight.size() - 1;
          for (const auto & d : inspection) {
            if (distance(f.flight.back(), d) > 0.05) f.flight.push_back(d);
          }
        }
        if (!stand.empty()) {  // point to point, at once
          f.steps = plan_to_stand(stand, robot, 0, f.flight, f.begin, {}, std::max(6.0, time_limit), false);
          if (f.steps.empty()) throw std::runtime_error("no way to the place where the robot stands");
          f.bad = 0.0;
          most = 1e9;
          return f;
        }
        // 2026-12-30 (option A): the robot does not follow the drone's way TO the inspection (it went
        // 9 m forward and back again at the start): until the inspection begins it is the place where
        // it begins. Those points carry an early sample: the robot drives there at once.
        auto shadow = f.flight;
        const size_t b0 = std::min<size_t>(f.begin, shadow.empty() ? 0 : shadow.size() - 1);
        for (size_t i = 0; i < b0; ++i) shadow[i] = shadow[b0];
        // only the width of the body: narrow places stay open (its length is not looked at)
        for (const double room : {c.half + c.body_min, c.half, 0.2}) {
          const cable::ProjectionPath pp{floor, room};
          f.steps = pp.plan(shadow, start);
          float x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
          for (const auto & e : f.steps) { x0 = std::min(x0, e.x); x1 = std::max(x1, e.x); y0 = std::min(y0, e.y); y1 = std::max(y1, e.y); }
          RCLCPP_WARN(
            get_logger(), "%s: loose, room %.2f: %zu points in x %.1f..%.1f y %.1f..%.1f, %d samples without a way, %d without a free place (floor %dx%d from %.1f %.1f)",
            piece.c_str(), room, f.steps.size(), x0, x1, y0, y1, pp.missed, pp.unsnapped, floor.nx, floor.ny, floor.x0, floor.y0);
          if (f.steps.size() > 2) break;
        }
        f.bad = 0.0;
        double length = 0.0;
        for (size_t i = 1; i < f.steps.size(); ++i) length += std::hypot(f.steps[i].x - f.steps[i - 1].x, f.steps[i].y - f.steps[i - 1].y);
        RCLCPP_WARN(get_logger(), "%s: loose path of the robot %.1f m for %.1f m of flight", piece.c_str(), length, f.flight.size() * 0.25);
        if (f.steps.size() < 2) f.steps.push_back(f.steps.back());  // it stands: still a plan
        p.refused = false;
        most = 1e9;
        return f;
      };
      bool too_small = false;
      if (!stand.empty()) {
        too_small = true;  // nothing to search with the drone
        t = loose("it stands in one place");
      } else if (always_loose_) {  // 2026-12-30: fast, no cable/reach rules: the robot follows the drone's shadow
        too_small = true;
        t = loose("always_loose");
      } else if (planner.keep) {  // is there any place in it at all from which the robot can follow? A second instead of all the ways there
        auto anywhere = planner;
        anywhere.late = area_late_;
        anywhere.body_min(0.04);
        anywhere.inspection(inspection, 0);
        try {
          anywhere.search(inspection, {}, goal);
        } catch (const std::runtime_error & e) {
          if (!loose_plan_) {
            p.refused = true;
            throw std::runtime_error("the area of " + target + " is too small for its inspection (" + e.what() + ")");
          }
          too_small = true;
          t = loose(std::string("its area is too small (") + e.what() + ")");
        }
      }
      bool timed_out = false;
      const auto search_in_time = [&] {
        try {
          search();
        } catch (const std::runtime_error & e) {
          if (std::string(e.what()) != "time limit") throw;
          timed_out = true;
          t = cable::Transfer{};
          t.why = "not planned within " + std::to_string(static_cast<int>(time_limit)) + " s";
          RCLCPP_WARN(get_logger(), "%s: %s, the loose plan instead", piece.c_str(), t.why.c_str());
        }
      };
      if (!too_small) search_in_time();
      // Not in its small area in time: a bit later is better than not at all, but never outside after that.
      if (!too_small && !timed_out && planner.keep && area_late_ > 0.0 && (t.steps.empty() || t.bad > most)) {
        RCLCPP_WARN(get_logger(), "%s: not inside its area when the inspection begins, tried again with %.1f m more", piece.c_str(), area_late_);
        p.late = planner.late = area_late_;
        search_in_time();
      }
      if (loose_plan_ && !too_small && (t.steps.empty() || t.bad > most)) {
        t = loose(t.steps.empty() ? (t.why.empty() ? "no path" : t.why) : "the robot can not follow all of it");
      }
      if (planner.keep && (t.steps.empty() || t.bad > most)) {
        p.refused = true;
        throw std::runtime_error("no way that keeps the robot in the area of " + target + " (" + (t.why.empty() ? "it can not follow the drone" : t.why) + ")");
      }
      if (t.steps.empty()) {
        RCLCPP_ERROR(
          get_logger(), "%s: no path from robot %.3f %.3f %.3f, drone %.3f %.3f %.3f, cable %.2f m from things",
          piece.c_str(), robot.x, robot.y, robot.yaw, from.x, from.y, from.z,
          planner.cable(robot.x, robot.y, robot.yaw, from));
        throw std::runtime_error(t.why);
      }
      if (t.bad > most) throw std::runtime_error("the robot can not follow all of the inspection from here");
      begin = p.flight.size() + t.begin;
      for (auto & e : t.steps) {
        if (e.k >= 0) e.k += climb;
      }
      p.flight.insert(p.flight.end(), t.flight.begin(), t.flight.end());
      make_legs(t.steps, p);
      for (auto & l : p.legs) {  // stands until the drone is up
        for (auto & q : l.points) q.k = std::max(q.k, climb);
      }
      p.s = {0.0};
      for (size_t i = 1; i < p.flight.size(); ++i) {
        p.s.push_back(p.s.back() + distance(p.flight[i - 1], p.flight[i]));
      }
      p.begin = p.s[begin];
      if (climb > 0) p.climb_s = p.s[std::min<size_t>(climb, p.s.size() - 1)];
    } catch (const std::exception & e) {
      p.problem = e.what();
    }
    return p;
  }

  /// The steps are arcs; cut into legs of one gear with a point every SPACING.
  static void make_legs(const std::vector<cable::Step> & steps, Plan & p)
  {
    for (size_t i = 1; i < steps.size(); ++i) {
      const auto & a = steps[i - 1];
      const auto & b = steps[i];
      const double d = std::hypot(b.x - a.x, b.y - a.y);
      if (d < 1e-3) continue;  // stands
      if (p.legs.empty() || p.legs.back().gear != b.gear) {
        p.legs.push_back({b.gear, {{a.x, a.y, a.yaw, b.k, 0.0}}});
      }
      auto & q = p.legs.back().points;
      const double turn = std::remainder(b.yaw - a.yaw, 2.0 * M_PI);
      const int n = std::max(1, static_cast<int>(std::lround(d / SPACING)));
      const double s0 = q.back().s;
      const double bearing = std::atan2(b.y - a.y, b.x - a.x);
      for (int j = 1; j <= n; ++j) {
        const double t = static_cast<double>(j) / n;
        // on the arc: chord of the part, turned by the part of the turn that is still to come
        const double part = std::abs(turn) > 1e-6 ? d * std::sin(turn * t / 2) / std::sin(turn / 2) : d * t;
        const double way = bearing - turn / 2 * (1.0 - t);
        q.push_back({a.x + part * std::cos(way), a.y + part * std::sin(way), a.yaw + turn * t, b.k, s0 + d * t});
      }
    }
  }

  double detour_wait() const { return astar_.use ? astar_.wait : obstacle_wait_; }
  double detour_again() const { return astar_.use ? astar_.again : obstacle_again_; }

  /// A way around for the robot alone, as the stuck recovery finds it: Hybrid A* (the
  /// freespace planner library with the recovery's tuning) from where the robot stands to a
  /// point on its path at least goal_ahead past where it is blocked, on the area with the
  /// obstacles of now.  The flight stays as it is; the cable is not looked at.  Then the old
  /// path on from that point.
  Plan astar_detour(
    Plan old, const Pose robot, const double drone_s, const cable::Obstacles & obstacles,
    const size_t leg, const double block_s) const
  {
    namespace fpa = autoware::freespace_planning_algorithms;
    Plan p = old;
    p.new_flight = false;
    p.from = drone_s;
    p.legs.clear();
    try {
      if (leg >= old.legs.size()) throw std::runtime_error("A*: no path left");
      // the area, obstacles of now in it
      auto floor = floor_;
      auto space = space_;
      obstacles.put_into(floor, space, 0.0);
      // During the inspection of a target: back into its small area; not out of it on the way (as far out as it is now).
      const auto * keep = drone_s >= old.begin ? area_of(old.target, old.piece) : nullptr;
      const double here = keep ? cable::Planner::inside(*keep, cable::Param{}, robot.x, robot.y, robot.yaw) : 0.0;
      const bool stay = keep && here >= -area_out_;
      constexpr double RES_A = 0.05;
      constexpr double SIZE = 20.0;
      nav_msgs::msg::OccupancyGrid g;
      g.header.frame_id = "map";
      g.info.resolution = RES_A;
      g.info.width = g.info.height = static_cast<uint32_t>(SIZE / RES_A);
      g.info.origin.position.x = robot.x - SIZE / 2;
      g.info.origin.position.y = robot.y - SIZE / 2;
      g.info.origin.orientation.w = 1.0;
      g.data.resize(size_t(g.info.width) * g.info.height);
      for (uint32_t j = 0; j < g.info.height; ++j) {
        for (uint32_t i = 0; i < g.info.width; ++i) {
          const double x = g.info.origin.position.x + (i + 0.5) * RES_A;
          const double y = g.info.origin.position.y + (j + 0.5) * RES_A;
          g.data[size_t(j) * g.info.width + i] = floor.at(x, y) < 0.01F || (stay && edge_at(*keep, x, y) < std::min(0.0, here) - 0.05) ? 100 : 0;
        }
      }
      // where it may end: on the path, past the blockage
      const auto pose_of = [](const Point & q) {
        geometry_msgs::msg::Pose m;
        m.position.x = q.x;
        m.position.y = q.y;
        m.orientation.z = std::sin(q.yaw / 2);
        m.orientation.w = std::cos(q.yaw / 2);
        return m;
      };
      struct Goal
      {
        size_t leg, i;
      };
      std::vector<Goal> goals;
      std::vector<geometry_msgs::msg::Pose> poses;
      double along = 0.0;  // [m] of path from the blockage
      double last = -1e9;
      for (size_t l = leg; l < old.legs.size() && along < astar_.goal_reach; ++l) {
        const auto & q = old.legs[l].points;
        const double from = l == leg ? block_s : q.front().s;
        for (size_t i = 0; i < q.size(); ++i) {
          if (q[i].s < from) continue;
          const double a = along + q[i].s - from;
          if (a > astar_.goal_reach) break;
          if (a < astar_.goal_ahead || a - last < 0.5) continue;
          if (std::abs(q[i].x - robot.x) > SIZE / 2 - 1.5 || std::abs(q[i].y - robot.y) > SIZE / 2 - 1.5) continue;
          if (keep && cable::Planner::inside(*keep, cable::Param{}, q[i].x, q[i].y, q[i].yaw) < 0.0) continue;
          last = a;
          goals.push_back({l, i});
          poses.push_back(pose_of(q[i]));
        }
        along += q.back().s - from;
      }
      if (goals.empty()) {  // hardly any path left: to its end
        const size_t l = old.legs.size() - 1;
        const auto & q = old.legs[l].points.back();
        const bool in_map = std::abs(q.x - robot.x) < SIZE / 2 - 1.5 && std::abs(q.y - robot.y) < SIZE / 2 - 1.5;
        if (in_map && (!keep || cable::Planner::inside(*keep, cable::Param{}, q.x, q.y, q.yaw) >= 0.0)) {
          goals.push_back({l, old.legs[l].points.size() - 1});
          poses.push_back(pose_of(q));
        }
      }
      if (goals.empty()) throw std::runtime_error(keep ? "A*: no place on the path inside the area of the target" : "A*: no place on the path to go to");
      // the search, as tuned for the stuck recovery (stuck_recovery/recovery_freespace_planner.param.yaml)
      fpa::PlannerCommonParam c{};
      c.time_limit = astar_.time_limit;
      c.theta_size = 120;
      c.curve_weight = 0.5;
      c.reverse_weight = 0.0;
      c.direction_change_weight = 3.0;
      c.lateral_goal_range = astar_.lateral;
      c.longitudinal_goal_range = astar_.longitudinal;
      c.angle_goal_range = astar_.angle;
      c.max_turning_ratio = 1.0;  // the turn below is the tightest already
      c.turning_steps = 3;
      c.obstacle_threshold = 100;
      fpa::AstarParam a{};
      a.search_method = "forward";
      a.only_behind_solutions = false;
      a.use_back = true;
      a.adapt_expansion_distance = true;
      a.expansion_distance = 0.5;
      a.near_goal_distance = 2.0;
      a.distance_heuristic_weight = 3.5;
      a.smoothness_weight = 0.5;
      a.obstacle_distance_weight = 1.75;
      a.goal_lat_distance_weight = 5.0;
      a.min_leg_length = astar_.min_leg;
      a.back_lookahead = 0.0;
      a.heuristic_obstacle_penalty = 2.0;
      a.heuristic_obstacle_range = 1.0;
      const cable::Param b{};
      constexpr double WHEELBASE = 1.0;  // any: with this steering it turns at min_turn_radius
      const fpa::VehicleShape shape(
        b.front + b.rear + astar_.margin, 2 * b.half + astar_.margin, WHEELBASE,
        std::atan(WHEELBASE / astar_.radius), b.rear + astar_.margin / 2);
      const fpa::VehicleShape escape(
        b.front + b.rear + 0.05, 2 * b.half + 0.05, WHEELBASE, std::atan(WHEELBASE / astar_.radius),
        b.rear + 0.025);
      fpa::AstarSearch search(c, shape, a);
      search.setStartEscape(escape, 0.8, 0.35);
      search.setMap(g);
      Point start{robot.x, robot.y, robot.yaw, 0, 0.0};
      if (!search.makePlan(pose_of(start), poses)) throw std::runtime_error("A*: no way around");
      const auto & w = search.getWaypoints().waypoints;
      if (w.size() < 2) throw std::runtime_error("A*: no way around");
      // which goal it went to
      const auto & end = w.back().pose.pose.position;
      size_t best = 0;
      for (size_t n = 1; n < goals.size(); ++n) {
        if (std::hypot(poses[n].position.x - end.x, poses[n].position.y - end.y) <
            std::hypot(poses[best].position.x - end.x, poses[best].position.y - end.y)) best = n;
      }
      const auto goal = goals[best];
      // the drone sample it may go on with now
      const int kd = static_cast<int>(
        std::upper_bound(old.s.begin(), old.s.end(), drone_s + 0.02) - old.s.begin());
      const int k = std::min(kd, old.legs[goal.leg].points[goal.i].k);
      // waypoints into legs, a point every SPACING (the waypoint says how it was reached)
      int cusps = 0;
      for (size_t n = 1; n < w.size(); ++n) {
        const auto & u = w[n - 1].pose.pose;
        const auto & v = w[n].pose.pose;
        const int gear = w[n].is_back ? -1 : 1;
        const double ya = tf2::getYaw(u.orientation);
        const double yb = tf2::getYaw(v.orientation);
        const double d = std::hypot(v.position.x - u.position.x, v.position.y - u.position.y);
        if (d < 1e-3) continue;
        if (p.legs.empty() || p.legs.back().gear != gear) {
          if (!p.legs.empty()) ++cusps;
          p.legs.push_back({gear, {{u.position.x, u.position.y, ya, k, 0.0}}});
        }
        auto & q = p.legs.back().points;
        const int m = std::max(1, static_cast<int>(std::lround(d / SPACING)));
        const double s0 = q.back().s;
        const double turn = std::remainder(yb - ya, 2.0 * M_PI);
        for (int j = 1; j <= m; ++j) {
          const double t = static_cast<double>(j) / m;
          q.push_back(
            {u.position.x + t * (v.position.x - u.position.x), u.position.y + t * (v.position.y - u.position.y),
             ya + turn * t, k, s0 + d * t});
        }
      }
      if (p.legs.empty()) throw std::runtime_error("A*: no way around");
      // the old path on from the goal
      const auto & og = old.legs[goal.leg];
      if (p.legs.back().gear != og.gear) ++cusps;
      if (cusps > astar_.max_cusps) {
        throw std::runtime_error("A*: way around turns " + std::to_string(cusps) + " times, too many");
      }
      // from where the way around really ends (within the goal ranges): not back over a bit of it
      const auto & e = p.legs.back().points.back();
      Leg rest{og.gear, {e}};
      rest.points.front().s = 0.0;
      for (size_t i = goal.i; i < og.points.size(); ++i) {
        const auto & r = og.points[i];
        const double ahead = og.gear * ((r.x - e.x) * std::cos(r.yaw) + (r.y - e.y) * std::sin(r.yaw));
        if (ahead < 0.1) continue;
        auto q = r;
        q.s = rest.points.back().s + std::hypot(r.x - rest.points.back().x, r.y - rest.points.back().y);
        rest.points.push_back(q);
      }
      rest.points.front().k = rest.points.size() > 1 ? rest.points[1].k : k;
      if (p.legs.back().gear == og.gear) {
        auto & q = p.legs.back().points;
        const double s0 = q.back().s;
        for (size_t i = 1; i < rest.points.size(); ++i) {
          auto r = rest.points[i];
          r.s += s0;
          q.push_back(r);
        }
      } else {
        if (rest.points.size() > 1) p.legs.push_back(std::move(rest));
      }
      for (size_t l = goal.leg + 1; l < old.legs.size(); ++l) p.legs.push_back(old.legs[l]);
    } catch (const std::exception & e) {
      p.problem = e.what();
      p.legs = old.legs;
    }
    return p;
  }

  /// The way back onto the path on the grid of the area (as the loose plan): Dijkstra, the body width
  /// only, gear changes where it turns back. When Hybrid A* finds nothing.
  Plan grid_detour(
    Plan old, const Pose robot, const double drone_s, const cable::Obstacles & obstacles,
    const size_t leg, const double block_s) const
  {
    Plan p = old;
    p.new_flight = false;
    p.from = drone_s;
    p.legs.clear();
    try {
      if (leg >= old.legs.size()) throw std::runtime_error("grid: no path left");
      auto floor = floor_;
      auto space = space_;
      obstacles.put_into(floor, space, 0.0);
      const cable::Param c{};
      size_t gl = leg, gi = 0;
      bool found = false;
      for (size_t l = leg; l < old.legs.size() && !found; ++l) {
        const auto & q = old.legs[l].points;
        for (size_t i = 0; i < q.size(); ++i) {
          if (l == leg && q[i].s < block_s + astar_.goal_ahead) continue;
          if (floor.at(q[i].x, q[i].y) < c.half) continue;
          gl = l;
          gi = i;
          found = true;
          break;
        }
      }
      if (!found) throw std::runtime_error("grid: no free place on the path");
      const auto & G = old.legs[gl].points[gi];
      const std::vector<cable::Drone> to{{G.x, G.y, 0.0, 0.3}};
      const std::vector<double> start{robot.x, robot.y, robot.yaw};
      std::vector<cable::Step> steps;
      for (const double room : {c.half + 0.1, c.half, 0.2}) {
        const cable::ProjectionPath pp{floor, room};
        steps = pp.plan(to, start);
        if (steps.size() >= 2 && pp.missed == 0) break;
      }
      if (steps.size() < 2) throw std::runtime_error("grid: no way");
      const int kd = static_cast<int>(std::upper_bound(old.s.begin(), old.s.end(), drone_s + 0.02) - old.s.begin());
      const int k = std::min(kd, G.k);
      for (auto & e : steps) e.k = k;
      make_legs(steps, p);
      if (p.legs.empty()) throw std::runtime_error("grid: no way");
      const auto & og = old.legs[gl];
      Leg rest{og.gear, {}};
      for (size_t i = gi; i < og.points.size(); ++i) {
        auto q = og.points[i];
        q.s -= og.points[gi].s;
        rest.points.push_back(q);
      }
      if (p.legs.back().gear == rest.gear) {
        auto & q = p.legs.back().points;
        const double s0 = q.back().s;
        for (size_t i = 1; i < rest.points.size(); ++i) {
          auto r = rest.points[i];
          r.s += s0;
          q.push_back(r);
        }
      } else if (rest.points.size() > 1) {
        p.legs.push_back(std::move(rest));
      }
      for (size_t l = gl + 1; l < old.legs.size(); ++l) p.legs.push_back(old.legs[l]);
    } catch (const std::exception & e) {
      p.problem = e.what();
      p.legs = old.legs;
    }
    return p;
  }

  /// The rest of the flight again, from where the robot stands, around what is there now.
  Plan make_detour(
    Plan old, const Pose robot, const cable::Drone drone, const double drone_s,
    const cable::Obstacles obstacles, const size_t leg, const double block_s) const
  {
    if (astar_.use) {
      auto a = astar_detour(old, robot, drone_s, obstacles, leg, block_s);
      if (a.problem.empty()) {
        a.kind = "way around A*";
        return a;
      }
      // 2026-12-30: Hybrid A* found nothing (behind pilar4 it stood 30 s): the way on the grid, no turning radius
      auto g = grid_detour(old, robot, drone_s, obstacles, leg, block_s);
      if (g.problem.empty()) {
        RCLCPP_WARN(get_logger(), "%s -> a way on the grid instead (no turning radius)", a.problem.c_str());
        g.kind = "way around grid";
        g.kind_why = a.problem;
        return g;
      }
      RCLCPP_WARN(get_logger(), "%s, and %s", a.problem.c_str(), g.problem.c_str());
      if (!astar_.cable_fallback) return a;
    }
    Plan p;
    p.target = old.target;
    p.piece = old.piece;
    p.skip = old.skip;
    p.offset = old.offset + drone_s;
    p.goal = old.goal;
    try {
      auto floor = floor_;
      auto space = space_;
      obstacles.put_into(floor, space, 0.15);
      if (drone_s < old.begin - 1.0) {  // still on the way to the target: the drone goes around it too
        auto q = make_plan(old.target, old.piece, old.skip, robot, drone, floor, space, plan_time_limit_);
        if (q.problem.empty()) {
          q.offset = old.offset + drone_s;
          return q;
        }
      }
      p.new_flight = false;  // the drone goes on with the flight it has
      size_t i = std::upper_bound(old.s.begin(), old.s.end(), drone_s) - old.s.begin();
      i = std::min(i ? i - 1 : 0, old.flight.size() - 2);
      // The drone waits while the robot begins: time for a turn before the flight goes on.
      constexpr int WAIT = 14;
      p.flight.assign(WAIT, old.flight[i]);
      p.flight.insert(p.flight.end(), old.flight.begin() + i, old.flight.end());
      cable::Planner planner(floor, space, robot_param_, &lanes_);
      back_inside(planner, robot);
      planner.keep = area_of(old.target, old.piece);
      set_nose(planner, old.piece);
      planner.approach = area_approach_;
      p.late = planner.late = area_late_;
      const size_t b = std::lower_bound(old.s.begin(), old.s.end(), old.begin) - old.s.begin();
      planner.inspection(p.flight, WAIT + (b > i ? b - i : 0));
      make_legs(planner.plan(p.flight, {robot.x, robot.y, robot.yaw}, p.goal), p);
      p.offset = old.offset + old.s[i];
      p.s = {0.0};
      for (size_t k = 1; k < p.flight.size(); ++k) {
        p.s.push_back(p.s.back() + distance(p.flight[k - 1], p.flight[k]));
      }
      p.from = drone_s - old.s[i];
      p.begin = std::max(0.0, old.begin - old.s[i]);
    } catch (const std::exception & e) {
      p.problem = e.what();
    }
    return p;
  }

  // ---------------------------------------------------------------- what the map does not know
  void on_cloud(const sensor_msgs::msg::PointCloud2 & m)
  {
    if (!active_ || !fresh_robot()) return;
    tf2::Transform t;
    try {
      tf2::fromMsg(buffer_->lookupTransform("map", m.header.frame_id, tf2::TimePointZero).transform, t);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "pointcloud: %s", e.what());
      return;
    }
    const cable::Param c;
    const double cy = std::cos(robot_->yaw);
    const double sy = std::sin(robot_->yaw);
    const tf2::Vector3 drum(robot_->x - c.drum_back * cy, robot_->y - c.drum_back * sy, robot_z_ + c.drum_z);
    const auto flying = drone_ ? std::optional<tf2::Vector3>(tf2::Vector3(drone_->x, drone_->y, drone_->z)) : std::nullopt;
    obstacles_.clear();
    if (m.width * m.height > 0) {
      sensor_msgs::PointCloud2ConstIterator<float> x(m, "x"), y(m, "y"), z(m, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        if (!std::isfinite(*x + *y + *z)) continue;
        const tf2::Vector3 p = t * tf2::Vector3(*x, *y, *z);
        const double h = p.z() - robot_z_;
        const double dx = p.x() - robot_->x;
        const double dy = p.y() - robot_->y;
        if (h < 0.15 || h > 1.9 || dx * dx + dy * dy > 100.0) continue;
        const double u = dx * cy + dy * sy;
        const double v = -dx * sy + dy * cy;
        if (u > -c.rear && u < c.front && std::abs(v) < c.half) continue;  // the robot itself
        if (flying) {  // the drone and its cable
          if (p.distance(*flying) < 0.6) continue;
          const tf2::Vector3 l = *flying - drum;
          const double k = std::clamp((p - drum).dot(l) / std::max(l.length2(), 1e-6), 0.0, 1.0);
          if (p.distance(drum + l * k) < 0.12) continue;
          // 2026-12-30 real tether: it sags under the straight line and the drone's position is off a bit:
          // everything near the cable seen from above (and near the drone) is the cable/drone
          if (cable_ignore_ > 0.0) {
            const double lx = flying->x() - drum.x(), ly = flying->y() - drum.y();
            const double kk = std::clamp(((p.x() - drum.x()) * lx + (p.y() - drum.y()) * ly) / std::max(lx * lx + ly * ly, 1e-6), 0.0, 1.0);
            if (std::hypot(p.x() - drum.x() - lx * kk, p.y() - drum.y() - ly * kk) < cable_ignore_) continue;
          }
        }
        obstacles_.add(p.x(), p.y());
      }
    }
    if (objects_ && (now() - objects_->header.stamp).seconds() < 1.0) add_objects(flying);
    obstacles_.finish(known_);
    t_cloud_ = now_s();
  }

  /// People and other things that move, also where they are in a moment.
  void add_objects(const std::optional<tf2::Vector3> & drone)
  {
    if (objects_->header.frame_id != "map") return;
    for (const auto & o : objects_->objects) {
      object_points(o, drone, [this](const double x, const double y) { obstacles_.add(x, y, 3); });
    }
  }

  /// The footprint of an object every 0.1 m, also where it is in up to 1.6 s when it moves.
  /// Nothing for the drone itself (seen near it) or for something larger than 4 m.
  template <typename F>
  static void object_points(
    const autoware_perception_msgs::msg::PredictedObject & o, const std::optional<tf2::Vector3> & drone, F && add)
  {
    const auto & k = o.kinematics.initial_pose_with_covariance.pose;
    const auto & size = o.shape.dimensions;
    if (drone && drone->distance(tf2::Vector3(k.position.x, k.position.y, k.position.z)) < 0.8) return;
    if (drone && std::hypot(drone->x() - k.position.x, drone->y() - k.position.y) < 1.5) return;  // the drone seen as a person
    if (std::max(size.x, size.y) > 4.0) return;
    const double a = yaw_of(k.orientation);
    const auto & v = o.kinematics.initial_twist_with_covariance.twist.linear;
    const double speed = std::hypot(v.x, v.y);
    for (double t = 0.0; t <= (speed > 0.3 ? 1.6 : 0.0); t += 0.4) {
      const double vx = (v.x * std::cos(a) - v.y * std::sin(a)) * t;
      const double vy = (v.x * std::sin(a) + v.y * std::cos(a)) * t;
      for (double i = -size.x / 2; i <= size.x / 2 + 1e-6; i += 0.1) {
        for (double j = -size.y / 2; j <= size.y / 2 + 1e-6; j += 0.1) {
          add(
            k.position.x + vx + i * std::cos(a) - j * std::sin(a),
            k.position.y + vy + i * std::sin(a) + j * std::cos(a));
        }
      }
    }
  }

  /// Nobody may be below the next metre of the flight. Only what perception recognised counts
  /// (not UNKNOWN): the own points of the lidar also find walls, pipes and noise beside the wall
  /// that the flight runs along, and held the robot for minutes with nobody there.
  /// Is a pedestrian what the robot stands before at block_pose_? Only then the drone is held: the
  /// edge of a pillar of the map came as an object and held the drone (2026-12-29 pilar7).
  /// No: it is something of the map. `what` says which one, for the log.
  bool object_at_block(std::string & what) const
  {
    using autoware_perception_msgs::msg::ObjectClassification;
    if (!objects_ || objects_->header.frame_id != "map" || (now() - objects_->header.stamp).seconds() > 1.0) {
      return false;
    }
    cable::Param c;
    c.rear = obstacle_body_rear_;
    const auto drone = drone_ ? std::optional<tf2::Vector3>(tf2::Vector3(drone_->x, drone_->y, drone_->z)) : std::nullopt;
    const double cs = std::cos(block_pose_.yaw), sn = std::sin(block_pose_.yaw);
    bool near = false;
    for (const auto & o : objects_->objects) {
      const auto best = std::max_element(
        o.classification.begin(), o.classification.end(),
        [](const auto & l, const auto & r) { return l.probability < r.probability; });
      // only a pedestrian holds the drone (2026-12-29): anything else, the drone inspects on
      const bool known = best != o.classification.end() && best->label == ObjectClassification::PEDESTRIAN;
      bool here = false;
      object_points(o, drone, [&](const double x, const double y) {
        const double dx = x - block_pose_.x, dy = y - block_pose_.y, u = dx * cs + dy * sn, v = -dx * sn + dy * cs;
        const double d = std::hypot(std::max({u - c.front, -c.rear - u, 0.0}), std::max(std::abs(v) - c.half, 0.0));
        if (d < obstacle_body_ + 0.3) here = true;
      });
      if (!here) continue;
      const auto & k = o.kinematics.initial_pose_with_covariance.pose.position;
      char text[120];
      std::snprintf(text, sizeof(text), "%s (class %d) at %.1f %.1f", known ? "a pedestrian" : "an object, no pedestrian",
                    best != o.classification.end() ? int(best->label) : -1, k.x, k.y);
      what = text;
      if (known) return true;
      near = true;
    }
    if (!near) what = "no perception object there";
    return false;
  }

  bool obstacles_near_flight() const
  {
    using autoware_perception_msgs::msg::ObjectClassification;
    if (!objects_ || objects_->header.frame_id != "map" || (now() - objects_->header.stamp).seconds() > 1.0) {
      return false;
    }
    const auto drone = drone_ ? std::optional<tf2::Vector3>(tf2::Vector3(drone_->x, drone_->y, drone_->z)) : std::nullopt;
    std::vector<cable::Obstacles::P> people;
    for (const auto & o : objects_->objects) {
      const auto best = std::max_element(
        o.classification.begin(), o.classification.end(),
        [](const auto & l, const auto & r) { return l.probability < r.probability; });
      if (best == o.classification.end() || best->label == ObjectClassification::UNKNOWN) continue;
      object_points(o, drone, [&people](const double x, const double y) { people.push_back({x, y}); });
    }
    for (size_t i = 0; i < plan_->flight.size() && plan_->s[i] < drone_s_ + 1.2; ++i) {
      const auto & d = plan_->flight[i];
      if (plan_->s[i] <= drone_s_ - 0.1) continue;
      for (const auto & q : people) {
        if (std::hypot(q.x - d.x, q.y - d.y) < 0.4) return true;
      }
    }
    return false;
  }

  /// How far the robot may go on its leg before body or cable come too near to something [m].
  double free_way(const Leg & leg, std::string & what) const
  {
    cable::Param c;
    c.rear = obstacle_body_rear_;   // the body as it is now (rear extension), for obstacles only
    // 2026-12-30 real drone: something stays at the rear (tether / people behind): the robot stood
    // "obstacle at the robot" for ever. Ahead only: the rear of the body is not looked at.
    if (obstacle_ignore_rear_) c.rear = 0.3;
    // Standing next to somebody it may still leave: only what gets nearer than now counts.
    const double here = obstacles_.body(robot_->x, robot_->y, robot_->yaw, c);
    const double here_line = drone_ ? obstacles_.line(robot_->x, robot_->y, robot_->yaw, *drone_, c) : 9.0;
    if (here < 0.05 && !obstacle_ignore_rear_) {
      what = "obstacle at the robot";
      block_pose_ = {robot_->x, robot_->y, robot_->yaw};
      return robot_s_;
    }
    for (const auto & q : leg.points) {
      if (q.s < robot_s_ - 0.05) continue;
      if (q.s > robot_s_ + obstacle_look_) break;
      const double b = obstacles_.body(q.x, q.y, q.yaw, c);
      const size_t k = std::min<size_t>(q.k, plan_->flight.size() - 1);
      const double l = obstacles_.line(q.x, q.y, q.yaw, plan_->flight[k], c);
      const bool body = b < std::min(obstacle_body_, here - 0.02);
      const bool line = check_cable_obstacles_ && l < std::min(obstacle_cable_, here_line - 0.02);
      if (body || line) {
        what = body ? "obstacle on the way" : "obstacle at the cable";
        block_pose_ = {q.x, q.y, q.yaw};
        return std::max(q.s - obstacle_stop_, robot_s_);
      }
    }
    return 1e9;
  }

  // ---------------------------------------------------------------- commands
  void on_target(const std::string & name)
  {
    remember_tour();
    was_inside_ = false;
    if (name.empty()) {
      RCLCPP_INFO(get_logger(), "inspection off");
      stop_trailing();
      stray_ = !target_.empty() && !done_;  // the robot does not follow any more: the drone must not go on
      plan_.reset();
      drop_ahead();
      between_ = false;
      pending_ = {};
      target_.clear();
      failed_.clear();
      set_active(false);
      publish_target_area();
      return;
    }
    if (pending_.valid()) {
      if (pending_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        RCLCPP_WARN(get_logger(), "still planning, '%s' ignored", name.c_str());
        return;
      }
      pending_.get();  // finished, but the robot was on hold: not wanted any more
    }
    if (!fresh_robot() || !fresh_drone()) {
      failed_ = "position of robot or drone not known";
      RCLCPP_ERROR(get_logger(), "%s: %s", name.c_str(), failed_.c_str());
      return;
    }
    // From here on the robot stands and the drone waits: the plan starts where they are.
    failed_.clear();
    again_failed_ = between_ = false;
    stop_trailing();
    plan_.reset();
    drop_ahead();
    target_ = name;
    begin_tour(name);
    t_target_ = now_s();
    stray_ = false;
    std::ofstream{marker_} << name;
    set_active(true);
  }

  /// The area that counts during the inspection, for RViz; empty: the whole one.
  void publish_target_area()
  {
    nav_msgs::msg::Path m;
    m.header.frame_id = "map";
    m.header.stamp = now();
    if (plan_ && area_of(plan_->target, plan_->piece)) {
      const auto & q = areas_.at(plan_->target).polygon;
      for (size_t i = 0; i <= q.size(); ++i) {
        geometry_msgs::msg::PoseStamped c;
        c.header = m.header;
        c.pose.position.x = q[i % q.size()][0];
        c.pose.position.y = q[i % q.size()][1];
        c.pose.orientation.w = 1.0;
        m.poses.push_back(c);
      }
    }
    pub_area_->publish(m);
  }

  void begin_planning()
  {
    if (target_.empty() || plan_) return;
    if (trail_ && target_ != "pulang") {
      if (failed_.empty() && have_maps_ && fresh_robot() && fresh_drone() && !pending_.valid()) start_trailing(on_tour() ? part_skip_ : 0.0);
      return;
    }
    // Another target half-way: a drone on its old flight would be somewhere else when the plan is there.
    constexpr uint16_t TAKE_OFF = 3;
    if (inspects() && now_s() > t_command_ + 1.0) command(DroneCommand::Request::HOVER);
    if (drone_state_ == TAKE_OFF || inspects()) t_target_ = now_s();
    if (now_s() - t_target_ < 0.2 || pending_.valid() || !failed_.empty()) return;
    if (!have_maps_ || !fresh_robot() || !fresh_drone() || std::abs(robot_v_) > 0.02) return;
    // The flight begins where the drone is: let it come to rest. Not for ever, it may sway.
    if (now_s() - t_rest_ < 0.7 && now_s() - t_target_ < 3.0) return;
    blocked_since_.reset();
    no_way_.clear();
    detour_ = false;
    launch_plan();
  }

  // ---------------------------------------------------------------- following the drone where it really is
  struct Route  // a flight of the file it may come onto
  {
    size_t part{0};
    std::string piece;
    Recorded r;
    std::vector<double> s;
  };
  struct Trail
  {
    std::vector<cable::Step> steps;
    std::string problem;
  };

  /// For RViz: the line from the roller to the drone, green: free of the body, yellow: nearly, red: the body is in the way; and where the drone may be.
  void publish_markers()
  {
    if (now_s() - t_markers_ < 0.2 || !fresh_robot() || !fresh_drone()) return;
    t_markers_ = now_s();
    visualization_msgs::msg::MarkerArray a;
    const auto add = [&](const int id, const int type) -> visualization_msgs::msg::Marker & {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "map";
      m.header.stamp = now();
      m.ns = "los";
      m.id = id;
      m.type = type;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = m.scale.z = 1.0;
      m.color.a = 1.0F;
      m.lifetime = rclcpp::Duration::from_seconds(1.0);
      a.markers.push_back(m);
      return a.markers.back();
    };
    const auto at = [](const double x, const double y, const double z) {
      geometry_msgs::msg::Point p;
      p.x = x;
      p.y = y;
      p.z = z;
      return p;
    };
    const auto & c = robot_param_;
    constexpr double ROLLER_Z = 0.3;
    const double x = robot_->x - c.drum_back * std::cos(robot_->yaw), y = robot_->y - c.drum_back * std::sin(robot_->yaw);
    const double turn = cable::Planner::los_angle(c, robot_->x, robot_->y, robot_->yaw, *drone_), off = std::abs(turn);
    const float red = off > c.los_like ? 1.0F : 0.1F, green = off > M_PI_2 ? 0.1F : 0.8F;
    using M = visualization_msgs::msg::Marker;
    auto & fan = add(0, M::TRIANGLE_LIST);
    fan.color.r = red;
    fan.color.g = green;
    fan.color.a = 0.25F;
    for (int i = -9; i < 9; ++i) {
      const double u = robot_->yaw + M_PI + M_PI_2 * i / 9.0, w = robot_->yaw + M_PI + M_PI_2 * (i + 1) / 9.0;
      fan.points.push_back(at(x, y, ground_z_ + 0.05));
      fan.points.push_back(at(x + 3.0 * std::cos(u), y + 3.0 * std::sin(u), ground_z_ + 0.05));
      fan.points.push_back(at(x + 3.0 * std::cos(w), y + 3.0 * std::sin(w), ground_z_ + 0.05));
    }
    auto & line = add(1, M::LINE_STRIP);
    line.scale.x = 0.04;
    line.color.r = red;
    line.color.g = green;
    line.points = {at(x, y, ground_z_ + ROLLER_Z), at(drone_->x, drone_->y, drone_->z)};
    auto & text = add(2, M::TEXT_VIEW_FACING);
    text.scale.z = 0.35;
    text.color.r = text.color.g = text.color.b = 1.0F;
    text.pose.position = at(robot_->x, robot_->y, ground_z_ + 2.0);
    text.text = std::to_string(static_cast<int>(std::lround(turn * 180.0 / M_PI))) + " deg";
    pub_markers_->publish(a);
  }

  // ---- the cable round the pillars. The straight line robot-drone knows nothing of how it came to be there: here the
  // angle the drone has gone round each pillar less that of the robot. 0: same side; 180 deg: the line goes through it; more: wound.
  struct Pillar
  {
    double x, y;
    double turn{0.0};  // [rad] of the drone ahead of the robot, counter-clockwise
    double robot{0.0}, drone{0.0};
    bool known{false};
  };
  std::vector<Pillar> pillars_;
  double wrap_go_{1.4}, wrap_most_{2.6}, t_unwrap_{-1e9};
  int round_{-1};  // the pillar the robot goes round now

  // ---- targets the robot does not go round: it stands in one place (diam.txt in data_dir: "TARGET x y yaw", base_link).
  std::map<std::string, std::vector<double>> stands_;
  bool use_stands_{true};

  void load_stands()
  {
    stands_.clear();
    std::ifstream in(dir_ + "/diam.txt");
    std::string name;
    for (double x, y, yaw; use_stands_ && in >> name >> x >> y >> yaw;) stands_[name] = {x, y, yaw};
    if (!stands_.empty()) RCLCPP_INFO(get_logger(), "%zu targets where the robot stands in one place", stands_.size());
  }

  // ---- parts along which the nose is to point one way (arah.txt in data_dir: "PART degrees"): away from the big thing in the
  // middle, the roller to it, because the drone flies nearer to it than the robot can drive.
  std::map<std::string, double> noses_;
  double nose_cost_{120.0};

  void load_noses()
  {
    noses_.clear();
    std::ifstream in(dir_ + "/arah.txt");
    std::string name;
    for (double yaw; in >> name >> yaw;) noses_[name] = yaw * M_PI / 180.0;
    if (!noses_.empty()) RCLCPP_INFO(get_logger(), "%zu parts along which the nose has a direction", noses_.size());
  }

  void set_nose(cable::Planner & planner, const std::string & piece) const
  {
    const auto a = noses_.find(piece);
    if (a == noses_.end()) return;
    planner.nose = a->second;
    planner.w_nose = nose_cost_;
  }

  /// Empty: it moves along with the drone.
  std::vector<double> stand_of(const std::string & piece) const
  {
    const auto a = stands_.find(piece);
    return a == stands_.end() ? std::vector<double>{} : a->second;
  }

  /// From where it is to that place, on the side of the pillar on which the cable stays free. wound: as it is now, empty: not known.
  std::vector<cable::Step> plan_to_stand(
    const std::vector<double> & stand, const Pose & robot, const int gear, const std::vector<cable::Drone> & flight, const size_t begin,
    const std::vector<Pillar> & wound, const double time_limit, const bool wait) const
  {
    const std::vector<double> start{robot.x, robot.y, robot.yaw};
    std::vector<cable::Round> around;
    for (size_t n = 0; n < pillars_.size() && flight.size() > 1; ++n) {
      cable::Round c{pillars_[n].x, pillars_[n].y, 0.0};
      const double r = std::atan2(robot.y - c.y, robot.x - c.x);
      const double d = std::atan2(flight[0].y - c.y, flight[0].x - c.x);
      c.turn = std::remainder(d - r, 2.0 * M_PI);
      if (n < wound.size() && wound[n].known && (near_pillar(wound[n], robot.x, robot.y) || near_pillar(wound[n], flight[0].x, flight[0].y))) {
        c.turn = wound[n].turn + std::remainder(d - wound[n].drone, 2.0 * M_PI) - std::remainder(r - wound[n].robot, 2.0 * M_PI);
      }
      around.push_back(c);
    }
    // on the way there it follows the drone as always, only its end is that place; point to point only when there is no such way
    auto r = cable::stand_follow(floor_, known_, space_, robot_param_, trail_param_, start, gear, stand, around, flight, begin, cable::Planner::steady_now() + time_limit);
    if (!r.empty()) return r;
    if (wait && begin > 20) throw std::runtime_error("no way with the drone to the place where the robot stands yet");  // it goes on following the drone
    RCLCPP_WARN(get_logger(), "no way with the drone to the place where the robot stands: point to point");
    return cable::stand_plan_round(floor_, known_, space_, robot_param_, trail_param_, start, gear, stand, around, flight, begin);
  }

  /// The drone goes round it, the robot does not: no side of it is better, no distance too near.
  void free_side(const std::string & piece, std::vector<cable::Drone> & flight) const
  {
    if (!stands_.count(piece)) return;
    for (auto & d : flight) {
      d.out = NAN;
      d.over = true;
    }
  }

  /// It still stands where it stood for the pillar before and the drone is on its way to this part: as far away as planned.
  bool leaves_stand() const { return on_tour() && part_ > 0 && part_ < parts_.size() && stands_.count(parts_[part_ - 1]) && drone_s_ < plan_->begin; }

  void load_pillars()
  {
    pillars_.clear();
    for (int n = 1; n < 50; ++n) {
      std::ifstream in(dir_ + "/pilar" + std::to_string(n) + ".txt");
      if (!in) break;
      double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
      for (std::string line; std::getline(in, line);) {
        double x, y;
        if (!(std::istringstream(line) >> x >> y)) continue;
        x0 = std::min(x0, x); x1 = std::max(x1, x);
        y0 = std::min(y0, y); y1 = std::max(y1, y);
      }
      if (x1 > x0) pillars_.push_back({(x0 + x1) / 2, (y0 + y1) / 2});
    }
    RCLCPP_INFO(get_logger(), "%zu pillars the cable must not be wound round", pillars_.size());
  }

  void follow_wraps()
  {
    if (!fresh_robot() || !fresh_drone()) return;
    for (auto & p : pillars_) {
      const double r = std::atan2(robot_->y - p.y, robot_->x - p.x);
      const double d = std::atan2(drone_->y - p.y, drone_->x - p.x);
      if (!p.known || drone_state_ <= 2) {  // on the floor: nothing wound
        p.turn = std::remainder(d - r, 2.0 * M_PI);
        p.known = true;
      } else {
        p.turn += std::remainder(d - p.drone, 2.0 * M_PI) - std::remainder(r - p.robot, 2.0 * M_PI);
      }
      p.robot = r;
      p.drone = d;
    }
  }

  static bool near_pillar(const Pillar & p, const double x, const double y) { return std::hypot(x - p.x, y - p.y) < 4.0; }

  /// [rad] the most round any pillar the drone or the robot is near.
  double cable_wrapped() const
  {
    double most = 0.0;
    for (const auto & p : pillars_) {
      if (near_pillar(p, drone_->x, drone_->y) || near_pillar(p, robot_->x, robot_->y)) most = std::max(most, std::abs(p.turn));
    }
    return most;
  }

  /// A place farther round the pillar, on the way the drone went; none: the robot is on its side already.
  std::optional<std::array<double, 2>> way_round(const Pose & from)
  {
    int at = -1;
    double most = wrap_go_;
    for (size_t n = 0; n < pillars_.size(); ++n) {
      const auto & p = pillars_[n];
      if (!near_pillar(p, drone_->x, drone_->y) && !near_pillar(p, robot_->x, robot_->y)) continue;
      const double t = std::abs(p.turn);
      if (t > (round_ == static_cast<int>(n) ? 0.6 : wrap_go_) && t > (at < 0 ? 0.0 : most)) {
        at = static_cast<int>(n);
        most = t;
      }
    }
    round_ = at;
    if (at < 0) return std::nullopt;
    const auto & p = pillars_[at];
    const double here = std::atan2(from.y - p.y, from.x - p.x);
    const double left = p.turn - std::remainder(here - p.robot, 2.0 * M_PI);
    const double go = std::copysign(std::min(std::abs(left), 1.2), left);
    const double r = std::clamp(std::hypot(from.x - p.x, from.y - p.y), 2.3, 2.8);
    const cable::ProjectionPath free{floor_, 0.4};
    std::array<double, 2> to{p.x + r * std::cos(here + go), p.y + r * std::sin(here + go)};
    int i = 0, j = 0;
    if (free.snap(to[0], to[1], i, j, 1.0)) to = {free.cx(i), free.cy(j)};
    return to;
  }

  /// [rad] at the beginning of a plan: standing at a pillar leaves the drone far round it, the next plan can only make it less.
  double wound_now(const std::vector<Pillar> & now, const Pose & start) const
  {
    double most = 0.0;
    for (const auto & q : now) {
      if (near_pillar(q, start.x, start.y) || (drone_ && near_pillar(q, drone_->x, drone_->y))) {
        most = std::max(most, std::abs(q.turn - std::remainder(std::atan2(start.y - q.y, start.x - q.x) - q.robot, 2.0 * M_PI)));
      }
    }
    return most;
  }

  /// [rad] the most the plan winds round a pillar, from how it is now. `at`: the sample of the flight where the drone is.
  double plan_winds(const Plan & p, const std::vector<Pillar> & now, const Pose & start) const
  {
    double most = 0.0;
    for (auto q : now) {
      q.turn -= std::remainder(std::atan2(start.y - q.y, start.x - q.x) - q.robot, 2.0 * M_PI);
      q.robot = std::atan2(start.y - q.y, start.x - q.x);
      size_t leg = 0, i = 0;
      for (size_t k = 0; k < p.flight.size(); ++k) {
        const double d = std::atan2(p.flight[k].y - q.y, p.flight[k].x - q.x);
        q.turn += std::remainder(d - q.drone, 2.0 * M_PI);
        q.drone = d;
        Point e{start.x, start.y, 0, 0, 0};
        while (leg < p.legs.size() && p.legs[leg].points[i].k <= static_cast<int>(k)) {
          e = p.legs[leg].points[i];
          const double r = std::atan2(e.y - q.y, e.x - q.x);
          q.turn -= std::remainder(r - q.robot, 2.0 * M_PI);
          q.robot = r;
          if (++i >= p.legs[leg].points.size()) {
            ++leg;
            i = 0;
          }
        }
        if (near_pillar(q, p.flight[k].x, p.flight[k].y)) most = std::max(most, std::abs(q.turn));
      }
    }
    return most;
  }

  Route route_of(const size_t n) const
  {
    Route q;
    q.part = n;
    q.piece = on_tour() ? parts_[n] : target_;
    q.r = load_recorded(target_, q.piece);
    if (q.r.flight.empty()) q.r.flight = load_flight(q.piece);
    q.s = {0.0};
    for (size_t i = 1; i < q.r.flight.size(); ++i) q.s.push_back(q.s.back() + distance(q.r.flight[i - 1], q.r.flight[i]));
    return q;
  }

  /// No plan for a part until the drone was through with it: the robot is on the next one now, else the drone is never found again after two parts.
  void trail_next_part(const size_t at)
  {
    try {
      auto next = routes_[1].part + 1 < parts_.size() ? std::optional<Route>{route_of(routes_[1].part + 1)} : std::nullopt;
      routes_.erase(routes_.begin());
      if (next) routes_.push_back(std::move(*next));
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s: %s", target_.c_str(), e.what());
      return;
    }
    part_ = trail_part_ = routes_[0].part;
    part_skip_ = 0.0;
    expect_ = std::max(0.1, routes_[0].s[at]);
    plan_->piece = routes_[0].piece;
    part_kind_.clear();
    part_kind_[part_] = {"mengekor", ""};
    t_next_ = now_s();
    join_failed_ = 0;
    publish_target_area();
    RCLCPP_WARN(get_logger(), "%s: the drone is on part %zu, %s, already: the robot follows it there", target_.c_str(), part_ + 1, routes_[0].piece.c_str());
  }

  /// The robot follows the drone until that is on the flight of its target; from there an inspection plan.
  /// skip: [m] of the first piece that were inspected before.
  void start_trailing(const double skip)
  {
    try {
      routes_.clear();
      const size_t last = on_tour() ? std::min(part_ + 2, parts_.size()) : 1;
      for (size_t n = on_tour() ? part_ : 0; n < (on_tour() ? last : 1); ++n) {
        routes_.push_back(route_of(n));
      }
      expect_ = 0.0;
      if (skip > 0.0) {
        double all = 0.0;
        const auto f = load_flight(routes_[0].piece);
        for (size_t i = 1; i < f.size(); ++i) all += distance(f[i - 1], f[i]);
        expect_ = std::max(0.0, routes_[0].s.back() - (all - skip));
      }
    } catch (const std::exception & e) {
      failed_ = e.what();
      RCLCPP_ERROR(get_logger(), "%s: %s", target_.c_str(), failed_.c_str());
      return;
    }
    Plan p;
    p.target = target_;
    p.piece = routes_[0].piece;
    p.new_flight = false;
    p.kind = "mengekor";
    p.flight = {*drone_, *drone_};
    p.s = {0.0, 0.0};
    plan_ = std::move(p);
    trailing_ = true;
    trail_part_ = part_;
    flew_ = moving_ = detour_ = manual_detour_ = was_inside_ = false;
    leg_ = 0;
    robot_s_ = drone_s_ = 0.0;
    t_trail_ = t_join_ = -1e9;
    t_on_route_ = t_wide_ = t_hover_ = t_moves_ = t_next_ = now_s();
    join_failed_ = 0;
    trail_gear_ = 0;
    no_way_.clear();
    blocked_since_.reset();
    part_kind_.clear();
    part_kind_[on_tour() ? part_ : 0] = {"mengekor", ""};
    publish_target_area();
    RCLCPP_INFO(get_logger(), "%s: the robot follows the drone, %.1f m from it, until it is on %s (from %.1f m)", target_.c_str(), trail_param_.distance, routes_[0].piece.c_str(), expect_);
  }

  /// [m] robot to drone as planned for where the drone is now: standing that far away is no reason to plan again.
  double planned_away() const
  {
    if (!plan_ || plan_->flight.empty()) return 0.0;
    const auto & s = plan_->s;
    const int k = std::clamp<int>(std::lower_bound(s.begin(), s.end(), drone_s_) - s.begin(), 0, static_cast<int>(plan_->flight.size()) - 1);
    const Point * at = nullptr;
    for (const auto & l : plan_->legs) {
      for (const auto & q : l.points) {
        if (!at || q.k <= k) at = &q;
      }
    }
    return at ? std::hypot(plan_->flight[k].x - at->x, plan_->flight[k].y - at->y) : 0.0;
  }

  /// In the middle of an inspection: from where the drone is on it now.
  void start_trailing_here()
  {
    remember_tour();
    const double left = part_end() - drone_s_;
    drop_ahead();
    start_trailing(0.0);
    if (trailing_ && !routes_.empty()) expect_ = std::max(0.0, routes_[0].s.back() - left);
    flew_ = true;
  }

  void stop_trailing()
  {
    trailing_ = false;
    anchor_.reset();
    if (join_.valid()) dropped_.push_back(std::move(join_));
    join_ = {};
  }

  /// Where on the flight of its target the drone is, only if it flies along it.
  /// anywhere: also in the middle of a single target (its flight goes round and crosses the way the drone comes on).
  std::optional<std::pair<size_t, size_t>> on_route(const bool anywhere) const
  {
    const auto & d = *drone_;
    const auto & b = drone_before_;
    const double moved = distance(b, d);
    for (size_t n = 0; n < routes_.size(); ++n) {
      const auto & q = routes_[n];
      // Coming back to a part that was left: not a later part that begins near here, before this one is nearly flown.
      if (n > 0 && !anywhere && expect_ > 0.0 && expect_ < routes_[0].s.back() - 6.0) break;
      if (n > 0 && anywhere && moved <= 0.1) break;
      const bool known = !anywhere && n == 0 && expect_ > 0.0;  // near where it left it; else (5 s) anywhere on it
      const double from = known ? expect_ - 4.0 : 0.0;
      const double to = known ? expect_ + 15.0 : anywhere ? 1e9 : on_tour() ? q.s[q.r.begin] + 30.0 : 2.0;
      double best = 0.5;
      size_t at = 0;
      for (size_t i = 1; i < q.s.size() && q.s[i] <= to; ++i) {
        if (q.s[i] < from) continue;
        const auto & u = q.r.flight[i - 1];
        const auto & v = q.r.flight[i];
        const double e = distance(v, d);
        if (at && !known && q.s[i] > q.s[at] + 1.5) break;  // the first pass, not a later one near it
        if (e >= best) continue;
        const double along = (v.x - u.x) * (d.x - b.x) + (v.y - u.y) * (d.y - b.y) + (v.z - u.z) * (d.z - b.z);
        if (moved > 0.1 && along < 0.5 * moved * distance(u, v)) continue;
        if (moved <= 0.1 && !known && i > 4) continue;  // it stands: only where the flight begins
        best = e;
        at = i;
      }
      if (at) return std::pair{n, at};
    }
    return std::nullopt;
  }

  /// A robot outside of the area (or at its very edge): the plan begins there and goes in again, around the things of the map.
  void back_inside(cable::Planner & planner, const Pose & robot) const
  {
    if (planner.body(robot.x, robot.y, robot.yaw) > 0.06) return;
    planner.things = &known_;
    planner.outside = 40.0;
  }

  /// The plan of the inspection from sample `at` of the flight on, from where the robot will be. No way there of the drone in it.
  Plan make_join(const std::string & target, const Route & q, const size_t at, const Pose robot, const std::vector<Pillar> wound, const double limit) const
  {
    Plan p;
    p.target = target;
    p.piece = q.piece;
    p.new_flight = false;
    try {
      const size_t a = std::min(at, q.r.flight.size() - 2);
      const std::vector<cable::Drone> rest(q.r.flight.begin() + a, q.r.flight.end());
      const size_t begin = q.r.begin > a ? q.r.begin - a : 0;
      std::ifstream in(dir_ + "/" + q.piece + ".akhir");
      for (double v = 0.0; in >> v;) p.goal.push_back(v);
      const auto stand = stand_of(q.piece);
      if (!stand.empty()) p.goal = {stand[0], stand[1], stand[2], 1.0};
      const std::vector<double> start{robot.x, robot.y, robot.yaw};
      const double away = std::hypot(rest[0].x - robot.x, rest[0].y - robot.y);
      const double most = std::max(2.0, away - 4.5 + 1.0);  // the distance at the beginning is nothing the path could help
      cable::Transfer t;
      const double t_end = cable::Planner::steady_now() + limit;
      std::string last = "no path";
      bool found = false;
      // The area is a must, and so is the small area of the target; only how soon the robot has to be in that differs:
      // it comes from somewhere. First with the rules of cable and distance (they also cut the search), then as the
      // parameters say. No plan: it goes on following the drone. A plan that winds the cable round a pillar is none.
      const auto * small = area_of(target, q.piece);
      struct Try
      {
        bool strict;
        double late;
      };
      const std::vector<Try> tries = small ? std::vector<Try>{{true, area_late_}, {true, 5.0}, {false, 5.0}, {true, 9.0}, {false, 9.0}} : std::vector<Try>{{true, 0.0}, {false, 0.0}};
      if (!stand.empty()) {  // point to point, at once
        t.steps = plan_to_stand(stand, robot, 0, rest, begin, wound, limit, true);
        if (t.steps.empty()) throw std::runtime_error("no way to the place where the robot stands");
        t.flight = p.flight = rest;
        t.begin = begin;
        make_legs(t.steps, p);
        p.kind_why = "stands in one place";
        found = true;
      }
      for (size_t k = 0; k < tries.size() && !found; ++k) {
        auto c = robot_param_;
        c.reach = std::max(7.5, away + 1.0);  // where it stands has to be in what is searched
        if (tries[k].strict) {
          c.reach_check = true;
          c.drone_min = 0.9;
          c.cable_never = 0.15;
        }
        cable::Planner planner(floor_, space_, c, &lanes_);
        planner.deadline = t_end;
        planner.keep = small;
        set_nose(planner, q.piece);
        planner.approach = area_approach_;
        p.late = planner.late = tries[k].late;
        back_inside(planner, robot);
        try {
          t = cable::follow_flight(planner, rest, begin, start, p.goal, q.r.next);
        } catch (const std::runtime_error & e) {
          last = e.what();
          break;
        }
        if (t.steps.empty() || t.bad > most) {
          last = t.steps.empty() ? t.why : "the robot can not follow all of it";
          continue;
        }
        p.flight = t.flight;
        p.legs.clear();
        make_legs(t.steps, p);
        const double wind = plan_winds(p, wound, robot);
        if (wind > std::max(wrap_most_, wound_now(wound, robot) + 0.15)) {
          last = "it winds the cable " + std::to_string(static_cast<int>(wind * 180.0 / M_PI)) + " deg round a pillar";
          continue;
        }
        char text[80];
        std::snprintf(text, sizeof(text), "%s, in its small area after %.0f m", tries[k].strict ? "all rules" : "looser rules", tries[k].late);
        p.kind_why = small ? text : tries[k].strict ? "" : "looser rules";
        found = true;
      }
      if (!found) throw std::runtime_error(last);
      p.s = {0.0};
      for (size_t i = 1; i < p.flight.size(); ++i) p.s.push_back(p.s.back() + distance(p.flight[i - 1], p.flight[i]));
      p.begin = p.s[t.begin];
      p.from = 1e-3;  // not ahead of the drone to where the inspection begins
    } catch (const std::exception & e) {
      p.problem = e.what();
    }
    return p;
  }

  /// `to` behind the rest of the present path of the robot: no jump, no stop between the same gear.
  void append_legs(std::vector<Leg> to)
  {
    std::vector<Leg> legs(plan_->legs.begin() + std::min(leg_, plan_->legs.size()), plan_->legs.end());
    for (auto & l : legs) for (auto & q : l.points) q.k = 0;
    for (size_t i = 0; i < to.size(); ++i) {
      if (i == 0 && !legs.empty() && legs.back().gear == to[i].gear) {
        auto & q = legs.back().points;
        const double s0 = q.back().s;
        for (size_t j = 1; j < to[i].points.size(); ++j) {
          auto e = to[i].points[j];
          e.s += s0;
          q.push_back(e);
        }
      } else {
        legs.push_back(std::move(to[i]));
      }
    }
    if (leg_ >= plan_->legs.size()) robot_s_ = 0.0;
    plan_->legs = std::move(legs);
    leg_ = 0;
  }

  void follow_trail(std::string & why, double & speed, double & behind, double & cable, double & beside_now)
  {
    constexpr auto NOW = std::chrono::seconds(0);
    constexpr uint16_t READY = 2, HOVER = 6;
    auto & legs = plan_->legs;
    const double t = now_s();
    const bool seen = fresh_drone();
    const bool stands = std::abs(robot_v_) < 0.02;
    double beside = 0.0;
    if (leg_ < legs.size()) {
      beside = beside_now = follow_robot();
      const double left = legs[leg_].points.back().s - robot_s_;
      if (stands && left < 0.12) {
        ++leg_;
        robot_s_ = 0.0;
        moving_ = false;
      }
    }
    if (drone_state_ > READY) flew_ = true;

    // the plan of the inspection is there
    if (join_.valid() && join_.wait_for(NOW) == std::future_status::ready) {
      auto p = join_.get();
      const auto e = end_of_trail();
      if (!p.problem.empty()) {
        ++join_failed_;
        t_join_ = t;  // from now, not from when it began: no following while it is searched, one search after the other and the robot never moves
        RCLCPP_WARN(get_logger(), "%s: no plan yet (%s), the robot goes on following the drone", p.piece.c_str(), p.problem.c_str());
      } else if (std::hypot(e.x - join_from_.x, e.y - join_from_.y) < 0.25 && std::abs(std::remainder(e.yaw - join_from_.yaw, 2.0 * M_PI)) < 0.2) {
        append_legs(std::move(p.legs));
        p.legs = std::move(plan_->legs);
        plan_ = std::move(p);
        trailing_ = false;
        anchor_.reset();
        if (on_tour()) {
          part_ = joined_part_ = routes_[join_route_].part;
          plan_->pieces.push_back({part_, plan_->begin, plan_->s.back()});
        }
        joined_from_ = on_tour() ? std::optional<std::pair<size_t, double>>{{trail_part_, expect_}} : std::nullopt;
        t_far_ = t_joined_ = t;
        if (on_tour()) part_skip_ = 0.0;  // an interruption: what is left of the tour stays known
        part_from_ = 0.0;
        drone_s_ = plan_->from;
        unseen_ = 0.35 * (t - t_join_) + 1.5;  // it flew on meanwhile
        t_on_flight_ = t_progress_ = t_stuck_end_ = t;
        plan_s_ = t - t_join_;
        part_kind_.clear();
        part_kind_[on_tour() ? part_ : 0] = {plan_->kind, plan_->kind_why};
        RCLCPP_INFO(
          get_logger(), "%s: the drone is on %s, %.1f m of flight left, %zu legs, planned in %.1f s while following%s%s", target_.c_str(),
          plan_->piece.c_str(), plan_->s.back(), plan_->legs.size(), plan_s_, plan_->kind_why.empty() ? "" : ", ", plan_->kind_why.c_str());
        publish_paths(false);
        publish_target_area();
        why = "";
        if (leg_ < plan_->legs.size() && auto_ && moving_) {  // this cycle as before, no gap in the trajectory
          speed = v_min_;
          publish_leg(plan_->legs[leg_], speed, std::min(robot_s_ + 0.3, plan_->legs[leg_].points.back().s));
        }
        return;
      }
    }

    if (!seen) {
      why = not_in_map_ ? "position of the drone is not in the map" : "position of the drone is old";
    } else {
      const cable::Planner check(floor_, space_, cable::Param{});
      cable = check.cable(robot_->x, robot_->y, robot_->yaw, *drone_);
      plan_->flight = {*drone_, *drone_};
      // is it on the flight of its target?
      const auto on = flew_ && (inspects() || drone_state_ == HOVER) ? on_route(false) : std::nullopt;
      const auto wide = !on && flew_ && inspects() ? on_route(true) : std::nullopt;
      if (!wide) t_wide_ = t;
      const auto & found = t - t_wide_ > 5.0 ? wide : on;
      if (!found) {
        t_on_route_ = t_next_ = t;
      } else {
        const auto on = found;
        if (on->first == 0) expect_ = std::max(0.1, routes_[0].s[on->second]);
        if (on->first != 1 || !on_tour()) t_next_ = t;
        if (t - t_next_ > 10.0 && !join_.valid()) {
          trail_next_part(on->second);
          return follow_trail_plan(t, beside, stands);
        }
        if (t - t_on_route_ > 0.8 && !join_.valid() && !trail_job_.valid() && t - t_join_ > (round_ >= 0 || cable_wrapped() > 0.8 ? 1.0 : 4.0) && dropped_.size() < 2 && auto_) {
          t_join_ = t;
          join_from_ = end_of_trail();
          join_route_ = on->first;
          join_ = std::async(std::launch::async, [this, n = target_, q = routes_[on->first], i = on->second, r = join_from_, w = pillars_, limit = join_failed_ < 2 ? 6.0 : 10.0] {
            return make_join(n, q, i, r, w, limit);
          });
        }
      }
      follow_trail_plan(t, beside, stands);
      // the end of it, seen from here only (there was no plan all the time)
      if (drone_state_ != HOVER || !flew_ || !auto_) t_hover_ = t;
      const auto & q = routes_[0];
      const bool through = expect_ > 0.0 && expect_ > q.s.back() - 0.7;
      if (on_tour() && through && !join_.valid()) {
        if (part_ + 1 < parts_.size()) {
          ++part_;
          start_trailing(0.0);
          flew_ = true;
        } else {
          done_ = true;
        }
        return;
      }
      done_ = !on_tour() && through && t - t_hover_ > 2.0;
    }

    double limit = 0.0;
    for (size_t l = leg_; l < legs.size(); ++l) behind += legs[l].points.back().s - (l == leg_ ? robot_s_ : 0.0);
    if (!auto_) {
      why = "not in autonomous mode";
    } else if (cable_stuck_) {
      why = CABLE_STUCK;
    } else if (seen && !flew_) {
      why = "waiting for the take off";
    }
    if (leg_ < legs.size()) {
      limit = legs[leg_].points.back().s;
      const double d = seen ? std::hypot(drone_->x - robot_->x, drone_->y - robot_->y) : 9.0;
      if (d < trail_param_.distance - 0.7 && cable > 0.2 && round_ < 0 && !join_.valid()) limit = robot_s_;  // near enough already
      const double gap = limit - robot_s_;
      if (why.empty()) {
        moving_ = moving_ ? gap > 0.02 : gap > 0.25 || (gap > 0.02 && leg_ + 1 < legs.size());
        if (moving_) speed = std::clamp(kp_ * gap, v_min_, std::min(trail_speed_, v_max_));
      }
      publish_leg(legs[leg_], speed, limit);
    }
    if (speed < 1e-3 || !stands) t_moves_ = t;
  }

  /// Where the robot will stand at the end of its present path.
  Pose end_of_trail() const { return leg_ < plan_->legs.size() ? end_of_path() : *robot_; }

  /// The short plan to the place near the drone, again and again.
  void follow_trail_plan(const double t, const double beside, const bool stands)
  {
    auto & legs = plan_->legs;
    if (trail_job_.valid()) {
      if (trail_job_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
      const auto r = trail_job_.get();
      const bool from_robot = !anchor_;
      const bool same = from_robot ? leg_ >= legs.size() || stands || beside > 0.4 || t - t_moves_ > 3.0 : leg_ == anchor_leg_ && leg_ < legs.size() && robot_s_ < *anchor_ + 0.05;
      const double at = anchor_.value_or(0.0);
      anchor_.reset();
      if (join_.valid() || !same) return;
      if (!r.problem.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "following the drone: %s", r.problem.c_str());
        return;
      }
      Plan p;
      make_legs(r.steps, p);
      if (from_robot) {
        legs.clear();
        leg_ = 0;
        robot_s_ = 0.0;
      } else {  // up to there as it is
        legs.erase(legs.begin() + leg_ + 1, legs.end());
        auto & q = legs[leg_].points;
        while (q.size() > 2 && q.back().s > at + 0.01) q.pop_back();
      }
      append_legs(std::move(p.legs));
      nav_msgs::msg::Path m;  // for RViz
      m.header.frame_id = "map";
      m.header.stamp = now();
      for (const auto & l : legs) {
        for (const auto & q : l.points) {
          geometry_msgs::msg::PoseStamped o;
          o.header = m.header;
          o.pose = point(q.x, q.y, q.yaw, 0.0).pose;
          m.poses.push_back(o);
        }
      }
      pub_path_->publish(m);
      return;
    }
    if (join_.valid() || !flew_ || !auto_ || t - t_trail_ < trail_every_) return;
    t_trail_ = t;
    Pose from = *robot_;
    if (leg_ < legs.size() && !stands) trail_gear_ = legs[leg_].gear;
    const int gear = trail_gear_;
    anchor_.reset();
    if (leg_ < legs.size()) {
      if (beside < 0.4 && t - t_moves_ < 3.0 && !stands) {  // on the way: from a bit ahead
        const auto & q = legs[leg_].points;
        const double s = robot_s_ + std::max(0.4, 1.0 * std::abs(robot_v_) + 0.2);
        const auto i = std::find_if(q.begin(), q.end(), [s](const Point & e) { return e.s >= s; });
        const auto & e = i == q.end() ? q.back() : *i;
        from = {e.x, e.y, e.yaw};
        anchor_ = e.s;
        anchor_leg_ = leg_;
      }
    }
    const auto via = way_round(from);
    auto to = *drone_;  // where it will be when the robot gets there, else the robot is always that much behind
    const double dt = t - t_mark_ + 1.0;
    const double vx = (to.x - drone_before_.x) / dt, vy = (to.y - drone_before_.y) / dt, v = std::hypot(vx, vy);
    if (v > 0.12 && v < 1.5) {
      to.x += vx * trail_ahead_;
      to.y += vy * trail_ahead_;
    }
    trail_job_ = std::async(std::launch::async, [this, from, gear, d = to, via, c = robot_param_, w = trail_param_] {
      Trail r;
      try {
        r.steps = cable::trail_plan(floor_, known_, space_, c, w, d, {from.x, from.y, from.yaw}, gear, via ? &*via : nullptr);
      } catch (const std::exception & e) {
        r.problem = e.what();
      }
      return r;
    });
  }

  void launch_plan()
  {
    t_plan_ = now_s();
    pending_ = std::async(std::launch::async, [this, n = target_, q = on_tour() ? parts_[part_] : target_, k = on_tour() ? part_skip_ : 0.0,
                                               r = *robot_, d = *drone_] {
      return make_plan(n, q, k, r, d, floor_, space_, plan_time_limit_);
    });
  }

  /// The drone flies a way of its own: a new plan from where it is, while it flies on. The old plan
  /// stays until the new one is there (the robot stands anyway: the drone is beside its flight).
  void follow_again(const double off)
  {
    RCLCPP_WARN(
      get_logger(), "%s: the drone flies its own way (%.1f m beside the flight, state %u): planned again from where it is",
      target_.c_str(), off, drone_state_);
    remember_tour();
    drop_ahead();
    following_ = true;
    launch_plan();
  }

  void finish_planning()
  {
    if (!pending_.valid() || pending_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    // A new flight sets a hovering drone going: not while the robot is on hold.
    constexpr uint16_t READY = 2;
    if (!auto_ && !target_.empty() && drone_state_ > READY) return;
    auto p = pending_.get();
    const bool following = following_;
    following_ = false;
    if (p.target != target_) return;
    detour_ = false;
    if (following && !p.problem.empty() && plan_) {
      RCLCPP_WARN(get_logger(), "%s: no plan from where the drone is (%s), the old one stays", target_.c_str(), p.problem.c_str());
      return;
    }
    if (!p.problem.empty() && plan_) {  // no way around: the old one stays, the robot too
      no_way_ = p.problem;
      RCLCPP_WARN(get_logger(), "no way around the obstacle: %s", no_way_.c_str());
      return;
    }
    no_way_.clear();
    blocked_since_.reset();
    if (!p.problem.empty() && !again_failed_ && !p.refused) {  // robot and drone never stand quite still: once more from where they are now
      again_failed_ = true;
      RCLCPP_WARN(get_logger(), "%s: %s, once more", target_.c_str(), p.problem.c_str());
      return;
    }
    if (!p.problem.empty()) {
      failed_ = p.problem;
      RCLCPP_ERROR(get_logger(), "%s: %s", target_.c_str(), failed_.c_str());
      return;
    }
    again_failed_ = false;
    plan_ = std::move(p);
    was_inside_ = false;
    publish_target_area();
    leg_ = 0;
    robot_s_ = 0.0;
    drone_s_ = plan_->from;
    unseen_ = 0.0;
    moving_ = false;
    if (on_tour() && plan_->pieces.empty()) plan_->pieces.push_back({part_, plan_->begin, plan_->s.back()});
    if (plan_->new_flight) part_from_ = 0.0;
    t_progress_ = now_s();
    RCLCPP_INFO(
      get_logger(), "%s: %.1f m of flight, %zu legs, planned in %.1f s", target_.c_str(),
      plan_->s.back(), plan_->legs.size(), now_s() - t_plan_);
    plan_s_ = now_s() - t_plan_;
    part_kind_.clear();
    part_kind_[on_tour() ? part_ : 0] = {plan_->kind, plan_->kind_why};
    publish_paths(plan_->new_flight);
    // It was held for this plan only (the next part could not be planned ahead): nobody else lets it go.
    constexpr uint16_t HOVER = 6;
    if (between_ && plan_->new_flight && drone_state_ == HOVER) command(DroneCommand::Request::RESUME);
    between_ = false;
  }

  void publish_paths(const bool flight)
  {
    const auto stamp = now();
    const auto pose = [&](const double x, const double y, const double z, const double yaw) {
      geometry_msgs::msg::PoseStamped m;
      m.header.frame_id = "map";
      m.header.stamp = stamp;
      m.pose.position.x = x;
      m.pose.position.y = y;
      m.pose.position.z = z;
      m.pose.orientation.z = std::sin(yaw / 2);
      m.pose.orientation.w = std::cos(yaw / 2);
      return m;
    };
    nav_msgs::msg::Path f;
    f.header.frame_id = "map";
    f.header.stamp = stamp;
    double t = 0.0;
    size_t first = 0;  // of a tour: the part that is flown now, the next one when the drone gets there
    size_t last = plan_->flight.size();
    if (!plan_->pieces.empty()) {
      const auto & s = plan_->s;
      last = std::upper_bound(s.begin(), s.end(), plan_->pieces.front().end - 1e-6) - s.begin() + 1;
      last = std::min(last, s.size());
      if (part_from_ > 0.0) first = std::lower_bound(s.begin(), s.end(), part_from_ - 1e-6) - s.begin();
    }
    for (size_t i = first; i < last; ++i) {
      const auto & d = plan_->flight[i];
      if (i > first) t += (plan_->s[i] - plan_->s[i - 1]) / d.v;
      f.poses.push_back(pose(d.x, d.y, d.z, std::isnan(d.out) ? 0.0 : d.out));
      f.poses.back().header.stamp = rclcpp::Time(stamp) + rclcpp::Duration::from_seconds(t);  // when it is there
    }
    if (flight) pub_flight_->publish(f);
    nav_msgs::msg::Path r;
    r.header = f.header;
    for (const auto & l : plan_->legs) {
      for (const auto & q : l.points) r.poses.push_back(pose(q.x, q.y, ground_z_, q.yaw));
    }
    pub_path_->publish(r);
  }

  // ---------------------------------------------------------------- following
  bool fresh_robot() const { return robot_ && now_s() - t_robot_ < odom_timeout_; }
  bool fresh_drone() const { return drone_ && !not_in_map_ && now_s() - t_drone_ < drone_timeout_; }

  /// Progress of the drone, never backward. Returns how far it is beside its flight.
  double follow_drone()
  {
    const auto & f = plan_->flight;
    double best = 1e9;
    double s = drone_s_;
    // the next part may go back the same way: not before this one is flown
    const double last = drone_s_ < part_end() - 0.3 ? part_end() - 1e-6 : 1e9;
    for (size_t i = 0; i + 1 < f.size(); ++i) {  // only near where it was: a flight passes places twice
      if (plan_->s[i + 1] < drone_s_ - 0.5 || plan_->s[i] > drone_s_ + follow_ahead_ + unseen_ || plan_->s[i] >= last) continue;
      const double l = plan_->s[i + 1] - plan_->s[i];
      if (l < 1e-6) continue;  // the drone waits
      const double t = std::clamp(
        ((drone_->x - f[i].x) * (f[i + 1].x - f[i].x) + (drone_->y - f[i].y) * (f[i + 1].y - f[i].y) +
         (drone_->z - f[i].z) * (f[i + 1].z - f[i].z)) / (l * l), 0.0, 1.0);
      const double d = std::hypot(
        f[i].x + t * (f[i + 1].x - f[i].x) - drone_->x, f[i].y + t * (f[i + 1].y - f[i].y) - drone_->y,
        f[i].z + t * (f[i + 1].z - f[i].z) - drone_->z);
      if (d < best) {
        best = d;
        s = plan_->s[i] + t * l;
      }
    }
    if (best < drone_off_) t_on_flight_ = now_s();
    if (best < drone_off_ || !drone_off_stop_) {
      drone_s_ = std::max(drone_s_, s);
      unseen_ = 0.0;
    }
    if (!drone_off_stop_ && best >= drone_off_ && now_s() - t_on_flight_ > rejoin_after_s_ && !find_drone_ahead(last)) {
      find_drone_ahead(1e9);  // it cut across the end of this part
    }
    return best;
  }

  /// The drone left its flight and may be on it again farther on than follow_drone() looks: the first such place, not
  /// more than 15 m on (more the longer it is lost) and only if it flies the way the flight goes there: it also crosses parts that come much later.
  bool find_drone_ahead(const double last)
  {
    const auto & f = plan_->flight;
    const auto & d = *drone_;
    const auto & b = drone_before_;
    const double moved = distance(b, d);
    if (moved < rejoin_min_move_) return false;
    const double reach = drone_s_ + rejoin_reach_ + rejoin_reach_rate_ * (now_s() - t_on_flight_);
    for (size_t i = 1; i < f.size() && plan_->s[i] < std::min(last, reach); ++i) {
      if (plan_->s[i] <= drone_s_ + 1.0 || distance(f[i], d) > rejoin_radius_) continue;
      const double along = (f[i].x - f[i - 1].x) * (d.x - b.x) + (f[i].y - f[i - 1].y) * (d.y - b.y) + (f[i].z - f[i - 1].z) * (d.z - b.z);
      if (along < rejoin_direction_ * moved * distance(f[i - 1], f[i])) continue;
      RCLCPP_WARN(get_logger(), "the drone is on its flight again, %.1f m farther on", plan_->s[i] - drone_s_);
      drone_s_ = plan_->s[i];
      t_on_flight_ = now_s();
      return true;
    }
    return false;
  }

  /// Progress of the robot on its leg. Returns how far it is beside it.
  double follow_robot()
  {
    const auto & q = plan_->legs[leg_].points;
    double best = 1e9;
    double s = robot_s_;
    for (size_t i = 0; i + 1 < q.size(); ++i) {
      if (q[i + 1].s < robot_s_ - 0.3 || q[i].s > robot_s_ + 0.6) continue;
      const double l = q[i + 1].s - q[i].s;
      const double t = ((robot_->x - q[i].x) * (q[i + 1].x - q[i].x) +
                        (robot_->y - q[i].y) * (q[i + 1].y - q[i].y)) / (l * l);
      const double e = std::clamp(t, 0.0, 1.0);
      const double d = std::hypot(
        q[i].x + e * (q[i + 1].x - q[i].x) - robot_->x, q[i].y + e * (q[i + 1].y - q[i].y) - robot_->y);
      if (d < best) {
        best = d;
        s = q[i].s + e * l;
      }
    }
    robot_s_ = s;
    return best;
  }

  /// It was inside the small area during this inspection and is out of it now, and its path does not lead back.
  /// A robot that comes late goes on along its path: that one ends inside.
  bool left_target_area()
  {
    const auto * keep = area_of(plan_->target, plan_->piece);
    if (!keep || drone_s_ < plan_->begin || leg_ >= plan_->legs.size()) {
      was_inside_ = false;
      return false;
    }
    const auto room = [&](const double x, const double y, const double yaw) {
      return cable::Planner::inside(*keep, cable::Param{}, x, y, yaw);
    };
    const auto & q = plan_->legs[leg_].points;
    const auto at = [&](const double s) {
      const auto i = std::find_if(q.begin(), q.end(), [s](const Point & p) { return p.s >= s; });
      return i == q.end() ? q.back() : *i;
    };
    const double here = room(robot_->x, robot_->y, robot_->yaw);
    const size_t k = std::min<size_t>(std::max(at(robot_s_).k, 0), plan_->s.size() - 1);
    if (here >= 0.0 && plan_->s[k] >= plan_->begin + plan_->late) was_inside_ = true;
    const auto next = at(robot_s_ + 0.4);
    return was_inside_ && here < -area_out_ && room(next.x, next.y, next.yaw) <= here + 0.02;
  }

  void on_timer()
  {
    if (again_) {
      remember_tour();
      again_ = false;
      plan_.reset();
      drop_ahead();
      set_active(true);
    }
    finish_planning();
    begin_planning();
    plan_ahead();
    if (stray_) hold_stray();
    if (done_) {
      std::remove(marker_.c_str());
    } else if (!target_.empty() && now_s() - t_marker_ > 1.0) {  // its age tells a crash from a new day
      t_marker_ = now_s();
      std::ofstream{marker_} << target_;
    }
    follow_wraps();
    std::string why;
    double speed = 0.0;
    double limit = 0.0;  // [m] on this leg
    double behind = 0.0;
    double cable = 9.0;
    bool end_of_part = false;
    double off_now = 0.0, beside_now = 0.0;  // for the status
    if (!plan_) {
      why = !failed_.empty() ? failed_ : target_.empty() ? "" : have_maps_ ? "planning" : "no map with inspection_area lanelets yet";
    } else if (!fresh_robot()) {
      why = "position of the robot is old";
    } else if (trailing_) {
      follow_trail(why, speed, behind, cable, beside_now);
    } else {
      const auto & legs = plan_->legs;
      const bool seen = fresh_drone();
      double off = seen ? follow_drone() : 0.0;
      off_now = off;
      if (trail_ && target_ != "pulang" && seen && auto_ && inspects() && !pending_.valid()) {
        // The plan is not of where the drone really is (another part, another way), or the robot stands far from it.
        const double away = std::hypot(drone_->x - robot_->x, drone_->y - robot_->y);
        const bool lost = off > again_off_ || (away > std::max(again_far_, planned_away() + 1.0) && std::abs(robot_v_) < 0.1 && !stands_.count(plan_->piece) && !leaves_stand());
        if (!lost) t_far_ = now_s();
        if (off < 0.8 && now_s() - t_joined_ > 10.0) joined_from_.reset();  // it was the right one
        if (now_s() - t_far_ > again_s_) {
          RCLCPP_WARN(
            get_logger(), "%s: the drone is %.1f m beside its flight and %.1f m from the robot: the robot follows the drone again", target_.c_str(), off, away);
          t_far_ = now_s();
          if (joined_from_ && on_tour() && off > again_off_) {  // back to the part it was on before
            const auto [part, expect] = *joined_from_;
            joined_from_.reset();
            drop_ahead();
            part_ = part;
            start_trailing(0.0);
            expect_ = part == joined_part_ ? 0.0 : expect;
            flew_ = true;
          } else {
            start_trailing_here();
          }
          return;
        }
      } else {
        t_far_ = now_s();
      }
      // Last gate of the take off: the drone says it is up (it inspects), although its position
      // has not been seen at the top of the climb yet. The position logic above stays.
      if (seen && plan_->climb_s > 0.0 && drone_s_ < plan_->climb_s && inspects()) {
        RCLCPP_INFO(
          get_logger(), "the drone says it is up (state %u) at %.2f m of %.2f m of the climb: the robot may go",
          drone_state_, drone_s_, plan_->climb_s);
        drone_s_ = plan_->climb_s;
        off = follow_drone();
      }
      enter_next_piece();
      // 2026-12-30 no_wait_start: the robot does not wait while the drone takes off and flies its
      // own way to where the inspection begins: it may drive there at once (and follow_lead ahead of the drone)
      const double free_s = std::max(
        drone_s_ + 0.02 + follow_lead_, no_wait_start_ && plan_->from <= 0.0 ? plan_->begin : 0.0);
      const size_t kd = std::upper_bound(plan_->s.begin(), plan_->s.end(), free_s) - plan_->s.begin();
      double beside = 0.0;
      if (leg_ < legs.size()) {
        beside = follow_robot();
        beside_now = beside;
        // the next leg when this one is driven to its end
        const double left = legs[leg_].points.back().s - robot_s_;
        const bool stands = std::abs(robot_v_) < 0.02;
        if (left < 0.03 || (stands && left < 0.12)) {
          if (stands) {
            ++leg_;
            robot_s_ = 0.0;
          }
        }
      }
      for (size_t l = leg_; l < legs.size(); ++l) {  // how far the drone lets it go
        double end = 0.0;
        for (const auto & q : legs[l].points) {
          if (q.k <= static_cast<int>(kd)) end = q.s;
        }
        if (l == leg_) limit = end;
        behind += end - (l == leg_ ? std::min(robot_s_, end) : 0.0);
        if (end < legs[l].points.back().s) break;
      }
      if (seen) {
        const cable::Planner check(floor_, space_, cable::Param{});
        cable = check.cable(robot_->x, robot_->y, robot_->yaw, *drone_);
      }
      if (seen && !drone_off_stop_ && off > drone_off_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "the drone is %.1f m beside its flight, the robot goes on (drone_off_stop: false)", off);
      }
      const bool left_area = stop_outside_area_ && left_target_area();
      if (left_area && !was_left_) no_way_.clear();  // that was about something else
      was_left_ = left_area;
      if (!auto_) {
        why = "not in autonomous mode";
      } else if (!seen) {
        why = not_in_map_ ? "position of the drone is not in the map" : "position of the drone is old";
      } else if (cable_stuck_) {
        why = CABLE_STUCK;     // only stand, until the drone says that it is free
      } else if (drone_off_stop_ && off > drone_off_) {
        why = "drone is beside its flight";
      } else if (leg_ < legs.size() && beside > robot_off_) {
        why = "robot is beside its path";
      } else if (left_area) {
        why = OUT_OF_AREA;
      } else if (check_cable_obstacles_ && cable < cable_min_ && behind < 0.1) {  // off with the cable check
        why = "cable is at an obstacle";
      }
      if (
        trail_ && target_ != "pulang" && why.empty() && !pending_.valid() && inspects() && !stands_.count(plan_->piece) && cable_wrapped() > wrap_most_ &&
        now_s() - t_unwrap_ > 8.0) {
        t_unwrap_ = now_s();
        RCLCPP_WARN(get_logger(), "%s: the drone is %.0f deg farther round a pillar than the robot: the robot goes after it", target_.c_str(), cable_wrapped() * 180.0 / M_PI);
        start_trailing_here();
        return;
      }
      if (trail_ && target_ != "pulang" && why == "robot is beside its path" && !pending_.valid()) {
        RCLCPP_WARN(get_logger(), "%s: the robot is %.1f m beside its path: planned again from where it is", target_.c_str(), beside);
        start_trailing_here();
        return;
      }
      // the way on may be another one: planned again from where the robot is (as for an obstacle)
      // An obstacle (or the cable at one) only stops it unless replan_on_obstacle: a way around may be far.
      bool blocked = (replan_on_obstacle_ && why == "cable is at an obstacle") ||
                     (replan_off_path_ && (why == "robot is beside its path" || why == OUT_OF_AREA));
      if (manual_detour_) {  // the operator: it stands, and as soon as it does, the way around
        if (why.empty()) why = "replan asked by the operator";
        if (std::abs(robot_v_) < 0.02 && !pending_.valid() && !detour_ && leg_ < legs.size() && drone_) {
          manual_detour_ = false;
          t_detour_ = t_plan_ = now_s();
          detour_ = true;
          RCLCPP_INFO(get_logger(), "the operator asked: looking for the way of the robot again");
          pending_ = std::async(
            std::launch::async,
            [this, p = *plan_, r = *robot_, d = *drone_, s = drone_s_, o = obstacles_, l = leg_,
             b = robot_s_] { return make_detour(p, r, d, s, o, l, b); });
        }
      }
      bool body_blocked = false;  // the robot stands before something in front of it
      if (use_obstacles_ && why.empty() && leg_ < legs.size()) {
        std::string what;
        if (now_s() - t_cloud_ > cloud_timeout_) {
          why = "no pointcloud";
        } else if (const double way = free_way(legs[leg_], what); way < limit) {
          limit = std::max(way, robot_s_);
          // the same way as below: standing, it does not start for less than 0.25 m
          if (limit - robot_s_ < (std::abs(robot_v_) < 0.02 ? 0.3 : 0.05)) {
            blocked = replan_on_obstacle_;
            body_blocked = what != "obstacle at the cable";
            why = what;
          }
        }
      }
      // Told to drive, but it does not move (a turn sharper than it can steer, wheels stuck): plan again.
      if (!why.empty() || leg_ >= legs.size() || !moving_ || std::abs(robot_v_) > 0.05) {
        t_progress_ = now_s();
      } else if (replan_stuck_s_ > 0.0 && now_s() - t_progress_ > replan_stuck_s_) {
        why = "robot does not follow its path";
        blocked = true;
      }
      if (use_obstacles_ && check_under_flight_ && why.empty() && obstacles_near_flight()) {
        why = "somebody under the way of the drone";
        blocked = drone_s_ < plan_->begin - 1.0;  // an inspection flight stays as it is: wait
      }
      if (blocked) t_blocked_ = now_s();
      if (!blocked) {
        if (!detour_ && now_s() - t_blocked_ > 1.0) blocked_since_.reset();  // not for a flicker
      } else if (!blocked_since_) {
        blocked_since_ = now_s();
        t_detour_ = now_s() + detour_wait() - detour_again();
      } else if (!detour_ && now_s() - t_detour_ > detour_again() && std::abs(robot_v_) < 0.02 && !pending_.valid()) {
        t_detour_ = t_plan_ = now_s();
        detour_ = true;
        RCLCPP_INFO(get_logger(), "%s, looking for a way around", why.c_str());
        pending_ = std::async(
          std::launch::async,
          [this, p = *plan_, r = *robot_, d = *drone_, s = drone_s_, o = obstacles_, l = leg_,
           b = std::max(limit, robot_s_)] { return make_detour(p, r, d, s, o, l, b); });
      }
      if (detour_) {
        why = "planning a way around";
      } else if (blocked && !no_way_.empty()) {
        why += ", no way around";
      }
      if (stop_outside_area_ && leg_ < legs.size() && why.empty()) {  // never out of the area; back into it is allowed
        const cable::Planner check(floor_, space_, cable::Param{});
        const double room = check.body(robot_->x, robot_->y, robot_->yaw);
        const auto & q = legs[leg_].points;
        const auto ahead = std::find_if(
          q.begin(), q.end(), [this](const Point & p) { return p.s > robot_s_ + 0.4; });
        const auto & next = ahead == q.end() ? q.back() : *ahead;
        // 2026-12-30: only when it gets worse (2 cm): outside at the door, a step along the edge stood for ever
        if (room < 0.0 && check.body(next.x, next.y, next.yaw) < room - 0.02) why = "robot leaves its area";
      }
      if (leg_ < legs.size() && why.empty()) {
        const double gap = limit - robot_s_;
        const double to_end = legs[leg_].points.back().s - robot_s_;
        // Started only for a way worth it, then kept until the place is reached.
        moving_ = moving_ ? gap > 0.02 : (gap > 0.25 || (gap > 0.02 && gap > to_end - 0.02));
        if (moving_) speed = std::clamp(kp_ * gap, v_min_, v_max_);
      }
      // The drone is through, the robot can not get further (an obstacle, no way around): its path
      // ends where it stands, and what comes next is planned from there (2026-12-29 pilar7).
      const bool drone_through = drone_s_ > plan_->s.back() - 0.3;
      const bool robot_stuck = leg_ < legs.size() && (body_blocked || blocked || why == "robot is beside its path" ||
                                                      why == "planning a way around" || !no_way_.empty());
      if (!drone_through || !robot_stuck) {
        t_stuck_end_ = now_s();
      } else if (now_s() - t_stuck_end_ > 3.0 && !pending_.valid()) {
        RCLCPP_WARN(
          get_logger(), "%s: the drone is through, the robot can not get further (%s): its path ends here",
          target_.c_str(), why.c_str());
        leg_ = legs.size();
        no_way_.clear();
        detour_ = false;
        drop_ahead();
        why.clear();
      }
      done_ = leg_ == legs.size() && drone_through;
      end_of_part = done_ && more_parts() && !ahead_.valid();
      if (done_ && more_parts()) done_ = false;
      if (end_of_part) done_ = false;
      if (done_ && on_tour()) next_part();  // all of it: the next time from the beginning
      // hover_only_for_obstacles: the drone is held only while the robot stands before an
      // obstacle in front of it (and while it looks for a way around it), never for the other
      // reasons and never because the robot is behind.
      // Only for a pedestrian; before anything else the drone flies on.
      std::string at_block;
      const bool by_object = body_blocked && object_at_block(at_block);
      if (body_blocked && (by_object != last_by_object_ || !was_blocked_)) {
        RCLCPP_WARN(
          get_logger(), "obstacle at %.1f %.1f: %s -> %s", block_pose_.x, block_pose_.y, at_block.c_str(),
          by_object ? "the drone is held" : "map, the drone goes on");
      }
      last_by_object_ = by_object;
      was_blocked_ = body_blocked;
      // 2026-12-29: no other limit (the operator: "the drone inspects on")
      if (body_blocked && !by_object) why += " (not a pedestrian, the drone goes on)";
      if (by_object) {
        obstacle_hold_ = true;
      } else if (body_blocked || (!blocked && !detour_)) {
        obstacle_hold_ = false;
      }
      // Out of the area of the target and no way back into it: the robot stands, the drone flies on (the operator, 2026-12-29).
      if (left_area && !no_way_.empty()) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000, "%s: the robot is out of its area and finds no way back: it stands, the drone flies on", target_.c_str());
      }
      // Never the rule: the drone is at the end of a part and the robot has no path for the next one yet.
      const bool no_next = more_parts() && plan_->pieces.size() == 1 &&
                           drone_s_ > plan_->s.back() - (ahead_.valid() ? 1.0 : 0.3);
      if (no_next && !held_) RCLCPP_WARN(get_logger(), "no path for the next part yet, the drone has to wait");
      if (!auto_hover_) {  // 2026-12-30: no hover by the planner; only on leaving AUTONOMOUS (mission/guard)
        hold_drone(false, 0.0);
      } else if (hover_only_for_obstacles_) {
        hold_drone((obstacle_hold_ || no_next) && auto_, 0.0);
      } else {
        hold_drone(no_next || (!why.empty() && why != "not in autonomous mode" && why != CABLE_STUCK), behind);
      }
      // On the way to a target: from where it hovers now, instead of waiting for ever.
      constexpr uint16_t HOVER = 6;
      // Flying on a way of its own (inspect 4, interruption 5, to a point 7), still on the way to
      // where this plan begins: follow it with a new plan from where it is.
      const bool own_way = drone_state_ == 4 || drone_state_ == 5 || drone_state_ == 7;
      if (
        why != "drone is beside its flight" || !own_way || follow_again_s_ <= 0.0 ||
        drone_s_ > plan_->begin - 1.0) {
        t_own_way_ = now_s();
      } else if (
        now_s() - t_own_way_ > follow_again_s_ && !pending_.valid() && fresh_robot() && fresh_drone() &&
        have_maps_ && std::abs(robot_v_) < 0.05) {
        t_own_way_ = now_s();
        follow_again(off);
      }
      if (why != "drone is beside its flight" || drone_state_ != HOVER || drone_s_ > plan_->begin - 1.0) {
        t_beside_ = now_s();
      } else if (now_s() - t_beside_ > 5.0 && !pending_.valid()) {
        RCLCPP_WARN(get_logger(), "the drone hovers beside its flight: planned again from there");
        again_ = true;
      }
      if (leg_ < legs.size()) publish_leg(legs[leg_], speed, limit);
    }
    if (active_ && (!plan_ || leg_ >= plan_->legs.size())) publish_stand();
    if (active_ && speed < 1e-3 && fresh_robot()) {  // the stuck recovery must know it is on purpose
      factor_->add(
        0.0, ego_pose_, autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true, 0.0, 0.0,
        why.empty() ? "waiting for the drone" : why);
    }
    factor_->publish();
    if (active_ && !why.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "robot stands: %s", why.c_str());
    }
    const auto kind = part_kind_.count(on_tour() ? part_ : 0) ? part_kind_.at(on_tour() ? part_ : 0) : std::pair<std::string, std::string>{"", ""};
    std::string kind_why = kind.second;
    for (auto & ch : kind_why) if (ch == '"' || ch == '\\') ch = '\'';
    char text[1400];
    std::snprintf(
      text, sizeof(text),
      "{\"state\": \"%s\", \"target\": \"%s\", \"why\": \"%s\", \"drone_s\": %.2f, \"flight\": %.2f, "
      "\"leg\": %zu, \"legs\": %zu, \"behind\": %.2f, \"cable\": %.2f, \"speed\": %.2f, \"drone_held\": %s, "
      "\"part\": \"%s\", \"part_n\": %zu, \"parts\": %zu, \"begin\": %.2f, "
      "\"plan\": \"%s\", \"plan_why\": \"%s\", \"plan_s\": %.1f, \"drone_off\": %.2f, \"robot_off\": %.2f, "
      "\"drone_state\": %u, \"auto\": %s, \"always_loose\": %s, \"obstacles\": %s, \"auto_hover\": %s, \"wound\": %.0f}",
      target_.empty() ? "IDLE" : !failed_.empty() ? "FAILED" : !plan_ ? "PLANNING" : done_ ? "DONE" : "FOLLOW",
      target_.c_str(), why.c_str(), plan_ ? plan_->offset + drone_s_ : 0.0,
      plan_ ? plan_->offset + part_end() : 0.0, leg_,
      plan_ ? plan_->legs.size() : 0, behind, cable, speed, held_ ? "true" : "false",
      on_tour() ? parts_[part_].c_str() : "", on_tour() ? part_ + 1 : 0, on_tour() ? parts_.size() : 0,
      plan_ && !trailing_ ? plan_->offset + plan_->begin : -1.0,
      plan_ ? kind.first.c_str() : "", kind_why.substr(0, 300).c_str(), plan_s_, off_now, beside_now,
      static_cast<unsigned>(drone_state_), auto_ ? "true" : "false", always_loose_ ? "true" : "false",
      use_obstacles_ ? "true" : "false", auto_hover_ ? "true" : "false",
      fresh_robot() && fresh_drone() ? cable_wrapped() * 180.0 / M_PI : 0.0);
    std_msgs::msg::String m;
    m.data = text;
    pub_status_->publish(m);
    publish_markers();
    if (end_of_part && auto_ && !pending_.valid()) next_part();
  }

  /// The drone waits while the robot is behind or can not go on, and is let go again by us only.
  void hold_drone(const bool trouble, const double behind)
  {
    constexpr uint16_t HOVER = 6;
    if (now_s() < t_command_ + 1.0) return;
    if (!held_ && inspects() && (trouble || behind > hover_behind_)) {
      command(DroneCommand::Request::HOVER);
      held_ = true;
    } else if (held_ && auto_ && !trouble && behind < resume_behind_) {
      if (drone_state_ == HOVER) command(DroneCommand::Request::RESUME);
      if (inspects()) held_ = false;
    } else if (held_ && inspects()) {
      command(DroneCommand::Request::HOVER);  // it did not hear it
    }
  }

  /// The inspection ended in the middle (this node was restarted, or it was switched off): the drone waits.
  void hold_stray()
  {
    constexpr uint16_t TAKE_OFF = 3;
    if (drone_state_ == 0 || drone_state_ == TAKE_OFF || now_s() < t_command_ + 1.0) return;
    if (inspects()) {
      RCLCPP_ERROR(get_logger(), "the robot does not follow the drone any more: drone told to hover");
      command(DroneCommand::Request::HOVER);
    } else {
      stray_ = false;
      std::remove(marker_.c_str());
      if (drone_state_ < TAKE_OFF && target_.empty()) {  // it is on the ground: nothing to wait for
        failed_.clear();
        set_active(false);
      }
    }
  }

  void command(const uint16_t code)
  {
    t_command_ = now_s();
    if (!cli_drone_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "no link to command the drone");
      return;
    }
    auto r = std::make_shared<DroneCommand::Request>();
    r->code = code;
    std_msgs::msg::String told;      // for RViz and the voice, as gama_inspection/drone_codes.hpp
    told.data = std::to_string(code) + (code == DroneCommand::Request::HOVER ? " HOVER" : " RESUME");
    pub_command_->publish(told);
    cli_drone_->async_send_request(r);
    cli_drone_->prune_pending_requests();
  }

  void set_active(const bool on)
  {
    active_ = on;
    moving_ = held_ = done_ = false;
    std_msgs::msg::Bool m;
    m.data = on;
    pub_active_->publish(m);
  }

  // ---------------------------------------------------------------- output
  TrajectoryPoint point(const double x, const double y, const double yaw, const double v) const
  {
    TrajectoryPoint p;
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.position.z = ground_z_;
    p.pose.orientation.z = std::sin(yaw / 2);
    p.pose.orientation.w = std::cos(yaw / 2);
    p.longitudinal_velocity_mps = static_cast<float>(v);
    return p;
  }

  // [m] of path behind the robot. The controllers take the first point that is within 60 degrees of
  // the robot and stop looking at the next one that is not: with 3 m behind it, in a double bend
  // they read the speed two metres back and drove on where the robot should stand. The sharpest
  // turn is 1 rad per metre, so on this length no point is that far off.
  static constexpr double BEHIND = 0.8;

  void publish_leg(const Leg & leg, const double speed, const double limit)
  {
    Trajectory t;
    t.header.frame_id = "map";
    t.header.stamp = now();
    const auto & q = leg.points;
    const double stop = std::max(limit, robot_s_) + run_out_;
    const auto beyond = [&](const Point & p, const double d, const double v) {  // straight on
      t.points.push_back(
        point(p.x + leg.gear * d * std::cos(p.yaw), p.y + leg.gear * d * std::sin(p.yaw), p.yaw, v));
    };
    const auto v_at = [&](const double s) {
      if (s > stop) return 0.0;
      const double v = std::sqrt(2.0 * accel_ * std::max(limit - s, 0.0));
      return leg.gear * std::min(speed, std::max(v, v_min_));
    };
    for (double d = 1.0; d > 0.05; d -= SPACING) beyond(q.front(), -d, v_at(0.0));
    for (const auto & p : q) {
      if (p.s < robot_s_ - BEHIND) continue;
      if (p.s > robot_s_ + 8.0) break;
      t.points.push_back(point(p.x, p.y, p.yaw, v_at(p.s)));
    }
    if (q.front().s < robot_s_ - BEHIND) t.points.erase(t.points.begin(), t.points.begin() + 10);
    if (q.back().s <= robot_s_ + 8.0) {
      for (double d = SPACING; d < run_out_ + 1.0; d += SPACING) beyond(q.back(), d, v_at(q.back().s + d));
    }
    pub_trajectory_->publish(t);
  }

  void publish_stand()
  {
    if (!robot_) return;
    Trajectory t;
    t.header.frame_id = "map";
    t.header.stamp = now();
    for (double d = -0.5; d < 1.05; d += SPACING) {
      t.points.push_back(point(
        robot_->x + d * std::cos(robot_->yaw), robot_->y + d * std::sin(robot_->yaw), robot_->yaw, 0.0));
    }
    pub_trajectory_->publish(t);
  }

  double v_max_{0.5}, v_min_{0.15}, accel_{0.3}, kp_{0.8}, run_out_{0.4}, drone_timeout_{0.5}, odom_timeout_{0.5};
  double drone_off_{0.8}, robot_off_{0.5}, hover_behind_{1.2}, resume_behind_{0.4}, cable_min_{0.10};
  bool use_obstacles_{true};
  bool check_under_flight_{false};  // "somebody under the way of the drone", off for now
  bool check_cable_obstacles_{false};  // "obstacle at the cable" from lidar/objects, off for now
  bool hover_only_for_obstacles_{true};
  bool auto_hover_ = false;  // the planner holds the drone only for an obstacle ahead
  bool obstacle_hold_{false};
  cable::Param robot_param_{};  // for the plans; min_turn_radius sets its turn
  struct AstarDetour
  {
    bool use{true}, cable_fallback{false};
    double wait{1.5}, again{1.0}, goal_ahead{2.0}, goal_reach{10.0}, margin{0.1}, min_leg{1.5};
    double time_limit{1500.0}, lateral{0.25}, longitudinal{0.5}, angle{30.0}, radius{1.3};
    int max_cusps{2};
  } astar_;
  double obstacle_body_rear_{0.3};  // [m] base_link to the rear of the body, for the obstacle stop
  bool replan_off_path_{true};
  bool replan_on_obstacle_{false};  // false: before an obstacle it only stands (and the drone hovers)   // robot beside its path: planned again from where it is
  double replan_stuck_s_{3.0};   // told to drive but standing this long: planned again; <= 0: never
  double t_progress_{0.0};
  double cloud_timeout_{1.0}, obstacle_body_{0.25}, obstacle_cable_{0.25}, obstacle_stop_{0.4};
  double obstacle_look_{3.0}, obstacle_wait_{4.0}, obstacle_again_{6.0};
  cable::Obstacles obstacles_;
  autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr objects_;
  double t_cloud_{-1e9}, t_detour_{0.0}, t_blocked_{-1e9};
  std::optional<double> blocked_since_;
  bool detour_{false};
  std::string no_way_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr sub_objects_;
  std::string dir_;
  cable::Grid2 floor_{};  // to the edge of the area
  cable::Lanes lanes_;    // directions of the lanelets
  bool stray_{false};     // the drone may still fly although nobody follows it
  std::string marker_;
  bool have_maps_{false};
  std::vector<cable::Lane> all_lanes_;
  std::vector<std::array<float, 3>> cloud_map_;
  rclcpp::Subscription<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr sub_vector_map_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_map_;
  cable::Grid2 known_{};  // to the nearest thing of the map
  cable::Grid3 space_{};

  std::optional<Pose> robot_;
  std::optional<cable::Drone> drone_;
  geometry_msgs::msg::Pose ego_pose_;
  double robot_z_{0.0}, ground_z_{0.0}, robot_v_{0.0}, t_robot_{0.0}, t_drone_{0.0}, t_command_{0.0}, t_plan_{0.0}, t_rest_{0.0}, t_target_{0.0}, t_marker_{0.0}, t_beside_{0.0}, t_own_way_{0.0};
  double follow_again_s_{3.0};
  bool drone_off_stop_{false};  // true: the robot stands while the drone is farther than drone_off_ beside its flight
  double t_on_flight_{0.0};
  cable::Drone drone_mark_{}, drone_before_{};  // where the drone was 0..1 s and 1..2 s ago
  double t_mark_{0.0};
  bool following_{false};  // the plan under way follows a drone on its own way
  bool use_target_areas_{true};
  std::map<std::string, cable::TargetArea> areas_;
  double area_late_{2.0}, area_approach_{3.0}, area_out_{0.3};
  bool was_inside_{false};  // the small area, during this inspection
  bool was_left_{false};
  bool manual_detour_{false};  // the operator asked for the way of the robot again
  bool last_by_object_{false}, was_blocked_{false};
  bool loose_plan_{true};
  bool always_loose_{true};
  bool obstacle_ignore_rear_{true};
  double cable_ignore_{0.8};
  bool no_wait_start_{true};
  double plan_s_{0.0};
  std::map<size_t, std::pair<std::string, std::string>> part_kind_;  // the plan of each part: kind, why
  double plan_time_limit_{5.0}, plan_time_limit_ahead_{60.0};
  double follow_ahead_{1.5}, rejoin_after_s_{1.0}, rejoin_radius_{1.0}, rejoin_reach_{30.0}, rejoin_reach_rate_{1.0}, rejoin_min_move_{0.10}, rejoin_direction_{0.3};
  double follow_lead_{0.0};
  double t_stuck_end_{0.0};
  mutable Pose block_pose_{0.0, 0.0, 0.0};  // where the body would be too near the obstacle (free_way)
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_replan_;
  bool again_{false};
  bool again_failed_{false};
  cable::Drone drone_rest_{};  // where it was when it last moved
  uint16_t drone_state_{0};
  double unseen_{0.0};         // [m] it may have flown this much while its position was not known
  bool cable_stuck_{false};    // the cable holds the drone back, it says
  bool not_in_map_{false};     // it says that its position is not (yet) the one in the warehouse: never used
  /// flies a path: the main inspection (4) or an interruption of it (5, the real drone)
  static constexpr char CABLE_STUCK[] = "cable of the drone is stuck";
  static constexpr char OUT_OF_AREA[] = "robot is out of the area of the target";
  bool inspects() const { return drone_state_ == 4 || drone_state_ == 5; }
  std::string tour_;                // the last tour, also while another target is inspected
  std::vector<std::string> parts_;
  size_t part_{0};
  double part_skip_{0.0};
  bool flights_from_file_{true};     // TOUR.terbang
  int parts_ahead_{2};               // parts of a tour planned while another one is flown
  std::future<Plan> ahead_;          // the part after the last one of the plan
  std::vector<std::future<Plan>> dropped_;
  Pose ahead_from_{};                // where the robot begins it
  double t_ahead_{0.0}, part_from_{0.0};  // [m] of the flight where the part flown now begins
  bool ahead_bad_{false};
  bool between_{false};              // the drone hovers only because the next part had to be planned
  bool auto_{false}, active_{false}, moving_{false}, held_{false}, done_{false};

  std::string target_, failed_;
  std::optional<Plan> plan_;
  size_t leg_{0};
  double robot_s_{0.0}, drone_s_{0.0};

  rclcpp::Publisher<Trajectory>::SharedPtr pub_trajectory_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_active_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_flight_, pub_path_, pub_area_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  double t_markers_{0.0};
  std::unique_ptr<planning_factor_interface::PlanningFactorInterface> factor_;
  rclcpp::Client<DroneCommand>::SharedPtr cli_drone_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_command_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_target_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odometry_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_drone_;
  rclcpp::Subscription<DroneStatus>::SharedPtr sub_status_;
  rclcpp::Subscription<OperationModeState>::SharedPtr sub_mode_;
  rclcpp::TimerBase::SharedPtr timer_;
  // following the drone on a way of its own
  bool trail_{true}, trailing_{false}, stop_outside_area_{false};
  cable::TrailParam trail_param_{};
  double trail_speed_{1.0}, trail_every_{0.6}, trail_ahead_{2.0};
  std::vector<Route> routes_;
  double again_off_{2.5}, again_far_{6.0}, again_s_{3.0}, t_far_{0.0}, t_joined_{0.0}, t_next_{0.0};
  int join_failed_{0};  // searches without a plan, one after the other
  size_t trail_part_{0}, joined_part_{0};
  std::optional<std::pair<size_t, double>> joined_from_;  // the part and [m] of it before the last plan was taken over
  double expect_{0.0};      // [m] of routes_[0]: how far it was flown before
  double t_trail_{-1e9}, t_join_{-1e9}, t_on_route_{0.0}, t_wide_{0.0}, t_hover_{0.0}, t_moves_{0.0};
  bool flew_{false};        // it has been on its way since the target came
  std::optional<double> anchor_;  // [m] of the leg from where the short plan under way goes on; none: from the robot
  size_t anchor_leg_{0};
  int trail_gear_{0};  // the gear it drove in last
  Pose join_from_{};
  size_t join_route_{0};
  std::future<Trail> trail_job_;
  std::future<Plan> join_;
  std::future<Plan> pending_;  // last: it is waited for before the maps go away
};
}  // namespace autoware::inspection_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<autoware::inspection_planner::InspectionPlannerNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("inspection_planner"), "%s", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
