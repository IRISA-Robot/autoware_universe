// Copyright 2026 azzamwildan462
// SPDX-License-Identifier: Apache-2.0
//
// ROS side of FollowCore. Keeps nothing that matters in memory: killed at any time and respawned,
// it holds the robot, looks at the current situation and carries on.

#include "autoware/follow_manager/follow_core.hpp"

#include <autoware/planning_factor_interface/planning_factor_interface.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_follow_manager_msgs/msg/follow_status.hpp>
#include <autoware_internal_planning_msgs/msg/velocity_limit.hpp>
#include <autoware_internal_planning_msgs/msg/velocity_limit_clear_command.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/route_state.hpp>
#include <autoware_planning_msgs/srv/clear_route.hpp>
#include <autoware_planning_msgs/srv/set_lanelet_route.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace autoware::follow_manager
{
using autoware_adapi_v1_msgs::msg::OperationModeState;
using autoware_follow_manager_msgs::msg::FollowStatus;
using autoware_internal_planning_msgs::msg::VelocityLimit;
using autoware_internal_planning_msgs::msg::VelocityLimitClearCommand;
using autoware_map_msgs::msg::LaneletMapBin;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_planning_msgs::msg::RouteState;
using autoware_planning_msgs::srv::ClearRoute;
using autoware_planning_msgs::srv::SetLaneletRoute;

namespace
{
constexpr int MAX_FAILED_CYCLES = 20;  // 2 s, then exit and be respawned
constexpr std::array<uint8_t, 4> ROUTE_MARK{'F', 'L', 'W', 'M'};  // our routes, also after a respawn

// Monotonic, not ROS time: a clock step must not make data look fresh or stale.
double now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

class FollowManagerNode : public rclcpp::Node
{
public:
  FollowManagerNode() : Node("follow_manager"), core_(read_params())
  {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    link_frame_ = declare_parameter<std::string>("aligned_frame", "drone_pad_link");
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    const auto latched = rclcpp::QoS{1}.transient_local();
    pub_limit_ = create_publisher<VelocityLimit>("~/output/velocity_limit", rclcpp::QoS{10}.transient_local());
    pub_clear_ = create_publisher<VelocityLimitClearCommand>(
      "~/output/clear_velocity_limit", rclcpp::QoS{10}.transient_local());
    pub_status_ = create_publisher<FollowStatus>("~/output/status", 1);
    stop_factor_ = std::make_unique<planning_factor_interface::PlanningFactorInterface>(
      this, "follow_manager");
    cli_clear_ = create_client<ClearRoute>("~/service/clear_route");
    cli_set_ = create_client<SetLaneletRoute>("~/service/set_lanelet_route");

    subscribe<LaneletMapBin>("~/input/vector_map", latched, [this](const auto & m) { on_map(m); });
    subscribe<std_msgs::msg::Bool>("~/input/enable", latched, [this](const auto & m) {
      core_.set_enabled(m.data, now_s());
    });
    subscribe<RouteState>("~/input/route_state", latched, [this](const auto & m) {
      core_.set_route_state(m.state);
    });
    subscribe<OperationModeState>("~/input/operation_mode", latched, [this](const auto & m) {
      core_.set_auto_mode(
        m.mode == OperationModeState::AUTONOMOUS && m.is_autoware_control_enabled);
    });
    subscribe<LaneletRoute>("~/input/route", latched, [this](const auto & m) {
      if (m.segments.empty()) return;
      route_end_ = m.segments.back().preferred_primitive.id;
      find_route_lane();
      core_.set_route(
        std::equal(ROUTE_MARK.begin(), ROUTE_MARK.end(), m.uuid.uuid.begin()),
        m.uuid.uuid == route_uuid_);
    });
    subscribe<std_msgs::msg::Empty>("~/input/watchdog", 1, [this](const auto &) {
      core_.set_watchdog(now_s());
    });
    subscribe<nav_msgs::msg::Odometry>("~/input/odometry", 1, [this](const auto & m) {
      ego_pose_ = m.pose.pose;
      const auto & p = m.pose.pose.position;
      const auto & q = m.pose.pose.orientation;
      const double yaw =
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      core_.set_odometry(now_s(), p.x, p.y, yaw, m.twist.twist.linear.x);
    });
    subscribe<geometry_msgs::msg::PoseStamped>("~/input/drone_pose", 1, [this](const auto & m) {
      if (m.header.frame_id != "map") {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000, "drone pose in frame '%s', need 'map'",
          m.header.frame_id.c_str());
      } else if (!core_.set_drone(now_s(), m.pose.position.x, m.pose.position.y)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000, "drone pose rejected (not finite or a jump)");
      }
    });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { on_timer(); });
  }

private:
  Params read_params()
  {
    Params p;
    const auto get = [this](const char * name, double & v) { v = declare_parameter<double>(name, v); };
    get("start_gap", p.start_gap);
    get("start_time", p.start_time);
    get("stop_gap", p.stop_gap);
    get("restart_gap", p.restart_gap);
    get("trail", p.trail);
    get("kp", p.kp);
    get("v_max", p.v_max);
    get("v_min", p.v_min);
    get("accel", p.accel);
    get("goal_margin", p.goal_margin);
    get("end_margin", p.end_margin);
    get("arrival_distance", p.arrival_distance);
    get("drone_timeout", p.drone_timeout);
    get("odom_timeout", p.odom_timeout);
    get("watchdog_timeout", p.watchdog_timeout);
    get("drone_filter", p.drone_filter);
    get("drone_max_speed", p.drone_max_speed);
    get("drone_max_lateral", p.drone_max_lateral);
    get("ego_max_outside", p.ego_max_outside);
    get("ego_max_yaw", p.ego_max_yaw);
    get("route_timeout", p.route_timeout);
    get("retry_interval", p.retry_interval);
    return p;
  }

  /// A bad message is logged, it does not take the node down.
  template <class F>
  void guarded(const char * what, F && f)
  {
    try {
      f();
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "%s: %s", what, e.what());
    }
  }

  template <class Msg, class F>
  void subscribe(const char * topic, const rclcpp::QoS & qos, F f)
  {
    subs_.push_back(create_subscription<Msg>(
      topic, qos, [this, topic, f](const typename Msg::ConstSharedPtr m) {
        guarded(topic, [&] { f(*m); });
      }));
  }

  void on_map(const LaneletMapBin & msg)
  {
    core_.set_lanes({}, "no usable inspection lanelet in the map");
    auto map = std::make_shared<lanelet::LaneletMap>();
    lanelet::utils::conversion::fromBinMsg(msg, map);
    const auto points = [](const lanelet::ConstLineString3d & line) {
      std::vector<Point> out;
      for (const auto & p : line) out.push_back({p.x(), p.y(), p.z()});
      return out;
    };
    struct Piece
    {
      lanelet::ConstLanelet lanelet;
      double ratio;
      bool used;
    };
    std::vector<Piece> pieces;
    for (const lanelet::ConstLanelet l : map->laneletLayer) {
      const std::string tag = l.attributeOr("drone_inspection", "no");
      if (tag != "yes") continue;
      const std::string bidirectional = l.attributeOr("bidirectional_driving", "no");
      const double ratio = l.attributeOr("prefer_lateral_ratio", 0.0);
      if (
        bidirectional != "yes" ||
        std::abs(l.attributeOr("prefer_lateral_ratio_reverse", ratio) + ratio) > 1e-6) {
        RCLCPP_ERROR(
          get_logger(),
          "lanelet %ld not used: needs bidirectional_driving=yes and prefer_lateral_ratio_reverse "
          "= -prefer_lateral_ratio (same path both ways)",
          static_cast<int64_t>(l.id()));
        continue;
      }
      pieces.push_back({l, ratio, false});
    }
    // Lanelets that share their end points and have the same ratio are one path.
    const auto joins = [](const Piece & a, const Piece & b) {
      return a.lanelet.leftBound().back().id() == b.lanelet.leftBound().front().id() &&
             a.lanelet.rightBound().back().id() == b.lanelet.rightBound().front().id() &&
             std::abs(a.ratio - b.ratio) < 1e-6;
    };
    std::map<int64_t, LanePath> lanes;
    rows_.clear();
    const auto collect = [&](Piece & first) {
      std::vector<RowPiece> ids;
      std::optional<LanePath> path;
      for (Piece * p = &first; p != nullptr;) {
        p->used = true;
        const LanePath part(
          points(p->lanelet.leftBound()), points(p->lanelet.rightBound()), p->ratio);
        if (path) {
          path->append(part);
        } else {
          path = part;
        }
        ids.push_back({p->lanelet.id(), path->length()});
        Piece * next = nullptr;
        for (auto & q : pieces) {
          if (q.used || !joins(*p, q)) continue;
          if (next) throw std::runtime_error("inspection lanelets fork");
          next = &q;
        }
        p = next;
      }
      RCLCPP_INFO(
        get_logger(), "inspection lanelet %ld, %zu in a row, %.1f m", ids.front().id,
        ids.size(), path->length());
      lanes.emplace(ids.front().id, *path);
      rows_[ids.front().id] = ids;
    };
    for (auto & p : pieces) {
      const bool first = std::none_of(
        pieces.begin(), pieces.end(), [&](const Piece & q) { return joins(q, p); });
      if (!first) continue;
      guarded("inspection lanelet", [&] { collect(p); });  // a bad one does not take the others
    }
    for (const auto & p : pieces) {
      if (!p.used) {
        RCLCPP_ERROR(
          get_logger(), "lanelet %ld not used: closed loop or bad row",
          static_cast<int64_t>(p.lanelet.id()));
      }
    }
    core_.set_lanes(lanes, "no usable inspection lanelet in the map");
    find_route_lane();
  }

  void find_route_lane()
  {
    core_.set_route_lane(0);
    for (const auto & [id, ids] : rows_) {
      const bool here = std::any_of(
        ids.begin(), ids.end(), [this](const RowPiece & p) { return p.id == route_end_; });
      if (here) core_.set_route_lane(id);
    }
  }

  void read_link()
  {
    if (core_.has_link()) return;  // static
    if (!tf_buffer_->canTransform(base_frame_, link_frame_, tf2::TimePointZero)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "waiting for the transform %s -> %s",
        base_frame_.c_str(), link_frame_.c_str());
      return;
    }
    const auto t = tf_buffer_->lookupTransform(base_frame_, link_frame_, tf2::TimePointZero)
                     .transform.translation;
    if (!std::isfinite(t.x) || !std::isfinite(t.y) || std::hypot(t.x, t.y) > 5.0) {
      throw std::runtime_error("impossible transform to " + link_frame_);
    }
    core_.set_link(t.x, t.y);
    RCLCPP_INFO(get_logger(), "%s is at x %.2f y %.2f", link_frame_.c_str(), t.x, t.y);
  }

  void request_route(const RouteRequest & r)
  {
    cli_clear_->prune_pending_requests();
    cli_set_->prune_pending_requests();
    if (!core_.lane() || !core_.ego_s() || !cli_clear_->service_is_ready() || !cli_set_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "mission planner not available");
      core_.set_route_result(r.generation, false, now_s());
      return;
    }
    std::copy(ROUTE_MARK.begin(), ROUTE_MARK.end(), route_uuid_.begin());
    for (size_t i = ROUTE_MARK.size(); i < route_uuid_.size(); ++i) {
      route_uuid_[i] = static_cast<uint8_t>(random_());
    }
    const auto goal = core_.lane()->at(r.goal_s);
    auto request = std::make_shared<SetLaneletRoute::Request>();
    request->header.frame_id = "map";
    request->header.stamp = now();
    request->uuid.uuid = route_uuid_;
    request->goal_pose.position.x = goal.position.x;
    request->goal_pose.position.y = goal.position.y;
    request->goal_pose.position.z = goal.position.z;
    request->goal_pose.orientation.z = std::sin(goal.yaw / 2.0);
    request->goal_pose.orientation.w = std::cos(goal.yaw / 2.0);
    // Only from a little behind the robot: where laps lie over each other, Autoware takes the
    // first lanelet of the route that is under the robot for the one it is on.
    constexpr double behind = 8.0;
    const double ego_s = *core_.ego_s();
    std::vector<int64_t> ids;
    double begin = 0.0;
    for (const auto & p : rows_.at(core_.lane_id())) {
      if (r.direction > 0 ? p.end_s > ego_s - behind : begin < ego_s + behind) ids.push_back(p.id);
      begin = p.end_s;
    }
    if (r.direction < 0) std::reverse(ids.begin(), ids.end());
    for (const auto id : ids) {
      autoware_planning_msgs::msg::LaneletSegment segment;
      segment.preferred_primitive.id = id;
      segment.preferred_primitive.primitive_type = "lane";
      segment.primitives.push_back(segment.preferred_primitive);
      segment.is_reversed = r.direction < 0;
      request->segments.push_back(segment);
    }

    const auto generation = r.generation;
    cli_clear_->async_send_request(
      std::make_shared<ClearRoute::Request>(),
      [this, request, generation](rclcpp::Client<ClearRoute>::SharedFuture) {
        if (generation != core_.generation()) return;  // given up in the meantime
        cli_set_->async_send_request(
          request, [this, generation](rclcpp::Client<SetLaneletRoute>::SharedFuture f) {
            guarded("set_lanelet_route", [&] {
              const auto status = f.get()->status;
              if (!status.success) {
                RCLCPP_WARN(get_logger(), "route refused: %s", status.message.c_str());
              }
              core_.set_route_result(generation, status.success, now_s());
            });
          });
      });
  }

  void publish_limit(const double v)
  {
    VelocityLimit m;
    m.stamp = now();
    m.max_velocity = static_cast<float>(v);
    m.sender = "follow_manager";
    pub_limit_->publish(m);
  }

  /// Tells the stuck recovery that the robot stands still on purpose. Sent every cycle, empty
  /// when the robot is not held: the receiver keeps the last message.
  void publish_stop_factor(const bool held, const std::string & reason)
  {
    if (held) {
      stop_factor_->add(
        0.0, ego_pose_, autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, core_.direction() >= 0, 0.0, 0.0,
        reason);
    }
    stop_factor_->publish();
  }

  void on_timer()
  {
    try {
      read_link();
      const auto out = core_.step(now_s());
      if (out.velocity_limit) {
        publish_limit(*out.velocity_limit);
        released_ = false;
      } else if (core_.enabled() && !released_) {  // also drops what a dead instance left behind
        VelocityLimitClearCommand m;
        m.stamp = now();
        m.command = true;
        m.sender = "follow_manager";
        pub_clear_->publish(m);
        released_ = true;
      }
      publish_stop_factor(out.velocity_limit && *out.velocity_limit < 1e-3, core_.reason());
      if (out.route) request_route(*out.route);

      const auto number = [](const std::optional<double> & v) {
        return static_cast<float>(v.value_or(std::numeric_limits<double>::quiet_NaN()));
      };
      FollowStatus s;
      s.stamp = now();
      s.pid = getpid();
      s.enabled = core_.enabled().value_or(false);
      s.state = static_cast<uint8_t>(core_.state());
      s.direction = static_cast<int8_t>(core_.direction());
      s.reason = core_.reason();
      s.lanelet_id = core_.lane_id();
      s.velocity_limit = number(out.velocity_limit);
      s.link_s = number(core_.link_s());
      s.drone_s = number(core_.drone_s());
      s.drone_speed = static_cast<float>(core_.drone_speed());
      pub_status_->publish(s);
      if (s.state != last_.state || s.direction != last_.direction || s.reason != last_.reason) {
        static const char * names[] = {"IDLE", "HOLD", "ROUTING", "MOVE", "STOPPING"};
        RCLCPP_INFO(
          get_logger(), "%s %s %s", names[s.state], s.direction > 0 ? "forward" : "reverse",
          s.reason.c_str());
      }
      last_ = s;
      failed_cycles_ = 0;
    } catch (const std::exception & e) {
      ++failed_cycles_;
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000, "cycle failed (%d): %s", failed_cycles_, e.what());
      if (core_.enabled().value_or(false)) {
        publish_limit(0.0);
        publish_stop_factor(true, "follow manager cycle failed");
      }
      if (failed_cycles_ >= MAX_FAILED_CYCLES) {
        RCLCPP_FATAL(get_logger(), "too many failed cycles, restarting");
        std::_Exit(3);
      }
    }
  }

  FollowCore core_;
  struct RowPiece
  {
    int64_t id;
    double end_s;  // where it ends on the path of the row [m]
  };
  std::map<int64_t, std::vector<RowPiece>> rows_;  // first lanelet of a row -> all of them
  int64_t route_end_{0};
  std::string base_frame_, link_frame_;
  std::array<uint8_t, 16> route_uuid_{};
  std::random_device random_;
  bool released_{false};
  int failed_cycles_{0};
  FollowStatus last_;
  geometry_msgs::msg::Pose ego_pose_;
  std::unique_ptr<planning_factor_interface::PlanningFactorInterface> stop_factor_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::Publisher<VelocityLimit>::SharedPtr pub_limit_;
  rclcpp::Publisher<VelocityLimitClearCommand>::SharedPtr pub_clear_;
  rclcpp::Publisher<FollowStatus>::SharedPtr pub_status_;
  rclcpp::Client<ClearRoute>::SharedPtr cli_clear_;
  rclcpp::Client<SetLaneletRoute>::SharedPtr cli_set_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace autoware::follow_manager

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<autoware::follow_manager::FollowManagerNode>());
  rclcpp::shutdown();
  return 0;
}
