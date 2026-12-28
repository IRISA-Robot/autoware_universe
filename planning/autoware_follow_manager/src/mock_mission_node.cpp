// Copyright 2026 azzamwildan462
// SPDX-License-Identifier: Apache-2.0
//
// MOCK of the state machine, simulation only: for every site: drive there -> enable follow -> command
// "start" to the drone -> wait until it has landed -> disable follow. Then drive to the end.

#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/srv/change_operation_mode.hpp>
#include <autoware_follow_manager_msgs/msg/drone_status.hpp>
#include <autoware_follow_manager_msgs/srv/drone_command.hpp>
#include <autoware_planning_msgs/msg/route_state.hpp>
#include <autoware_planning_msgs/srv/clear_route.hpp>
#include <autoware_planning_msgs/srv/set_waypoint_route.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using autoware_adapi_v1_msgs::msg::OperationModeState;
using autoware_adapi_v1_msgs::srv::ChangeOperationMode;
using autoware_follow_manager_msgs::msg::DroneStatus;
using autoware_follow_manager_msgs::srv::DroneCommand;
using autoware_planning_msgs::msg::RouteState;
using autoware_planning_msgs::srv::ClearRoute;
using autoware_planning_msgs::srv::SetWaypointRoute;

class MockMissionNode : public rclcpp::Node
{
public:
  MockMissionNode() : Node("mock_mission")
  {
    using V = std::vector<double>;
    starts_ = declare_parameter<V>("starts", V{});  // base_link x, y, yaw of every site
    const auto start = declare_parameter<V>("start", V{0.0, 0.0, 0.7854});  // when there is one
    if (starts_.empty()) starts_ = start;
    end_ = declare_parameter<V>("end", V{16.263, 16.263, 0.7854});
    if (starts_.empty() || starts_.size() % 3 != 0 || end_.size() != 3) throw std::invalid_argument("mock_mission: x, y, yaw");
    const auto latched = rclcpp::QoS{1}.transient_local();
    pub_enable_ = create_publisher<std_msgs::msg::Bool>("~/output/enable", latched);
    pub_state_ = create_publisher<std_msgs::msg::String>("~/output/state", latched);
    sub_route_ = create_subscription<RouteState>(
      "~/input/route_state", latched,
      [this](const RouteState::ConstSharedPtr m) { route_state_ = m->state; });
    sub_drone_ = create_subscription<DroneStatus>(
      "~/input/drone_status", 1, [this](const DroneStatus::ConstSharedPtr m) {
        if (!m->connected) return;  // keep what is known: silence is not "landed"
        idle_ = m->state <= 2;      // 1, 2: idle
        ready_ = m->state == 2;
        // Landed = came down (8), or was with the pilot (9), and is idle again. Idle without that
        // may be a restarted drone computer in the air.
        if (state_ != "INSPECT") coming_down_ = false;
        else if (!idle_) coming_down_ = m->state == 8 || m->state == 9;
      });
    command_ = create_client<DroneCommand>("~/service/drone_command");
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "~/input/odometry", 1,
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr m) { v_ = m->twist.twist.linear.x; });
    sub_mode_ = create_subscription<OperationModeState>(
      "~/input/operation_mode", latched, [this](const OperationModeState::ConstSharedPtr m) {
        auto_ = m->mode == OperationModeState::AUTONOMOUS;
        if (auto_) want_auto_ = false;
      });
    engage_ = create_client<ChangeOperationMode>("~/service/change_to_autonomous");
    clear_ = create_client<ClearRoute>("~/service/clear_route");
    set_ = create_client<SetWaypointRoute>("~/service/set_waypoint_route");
    enable(false);
    timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { on_timer(); });
  }

private:
  void enable(const bool on)
  {
    std_msgs::msg::Bool m;
    m.data = on;
    pub_enable_->publish(m);
  }

  void go(const std::string & next)
  {
    RCLCPP_INFO(get_logger(), "%s -> %s", state_.c_str(), next.c_str());
    state_ = next;
    ticks_ = 0;
  }

  /// Autoware drops to STOP at every arrival, so each leg engages once; a later STOP by the
  /// operator is left alone.
  void engage()
  {
    if (!want_auto_ || auto_ || !engage_->service_is_ready()) return;
    engage_->async_send_request(std::make_shared<ChangeOperationMode::Request>());
  }

  void drive(const std::vector<double> & to, const std::string & next)
  {
    if (busy_ || !clear_->service_is_ready() || !set_->service_is_ready()) return;
    busy_ = true;
    auto r = std::make_shared<SetWaypointRoute::Request>();
    r->header.frame_id = "map";
    r->header.stamp = now();
    r->goal_pose.position.x = to[0];
    r->goal_pose.position.y = to[1];
    r->goal_pose.orientation.z = std::sin(to[2] / 2.0);
    r->goal_pose.orientation.w = std::cos(to[2] / 2.0);
    clear_->async_send_request(
      std::make_shared<ClearRoute::Request>(),
      [this, r, next](rclcpp::Client<ClearRoute>::SharedFuture) {
        set_->async_send_request(r, [this, next](rclcpp::Client<SetWaypointRoute>::SharedFuture f) {
          busy_ = false;
          if (f.get()->status.success) {
            go(next);
            want_auto_ = true;
          } else {
            RCLCPP_WARN(get_logger(), "route refused: %s", f.get()->status.message.c_str());
          }
        });
      });
  }

  /// Asked again only while the drone still stands idle: "no answer" does not mean "not received".
  void start_drone()
  {
    if (started_ || asking_ || !ready_ || !auto_ || !command_->service_is_ready()) return;
    asking_ = true;
    auto r = std::make_shared<DroneCommand::Request>();
    r->code = DroneCommand::Request::START;
    command_->async_send_request(r, [this](rclcpp::Client<DroneCommand>::SharedFuture f) {
      asking_ = false;
      started_ = f.get()->result == DroneCommand::Response::ACCEPTED;
      RCLCPP_INFO(get_logger(), "drone start: %s", f.get()->message.c_str());
    });
    t_asked_ = ticks_;
  }

  void on_timer()
  {
    ++ticks_;
    const bool arrived =
      ticks_ > 4 && !want_auto_ && route_state_ == RouteState::ARRIVED && std::abs(v_) < 0.02;
    if (state_ == "START" && route_state_ >= RouteState::UNSET) {
      const auto at = starts_.begin() + 3 * static_cast<int64_t>(site_);
      drive({at, at + 3}, "TO_START");
    } else if (state_ == "TO_START" && arrived) {
      enable(true);
      want_auto_ = true;
      go("INSPECT");
    } else if (state_ == "INSPECT" && coming_down_ && idle_) {
      enable(false);
      started_ = false;
      ++site_;
      go("LEAVE");
    } else if (state_ == "LEAVE" && ticks_ > 3) {
      if (3 * site_ < starts_.size()) {
        go("START");
      } else {
        drive(end_, "TO_END");
      }
    } else if (state_ == "TO_END" && arrived) {
      go("FINISHED");
    }
    if (state_ == "INSPECT") {
      if (!idle_) started_ = true;
      if (asking_ && ticks_ - t_asked_ > 8) {  // the link node died with our request
        command_->prune_pending_requests();
        asking_ = false;
      }
      start_drone();
    }
    engage();
    std_msgs::msg::String s;
    s.data = state_;
    pub_state_->publish(s);
  }

  std::vector<double> starts_, end_;
  size_t site_{0};
  std::string state_{"START"};
  int route_state_{0}, ticks_{0}, t_asked_{0};
  double v_{0.0};
  bool busy_{false}, auto_{false}, want_auto_{false};
  bool idle_{true}, ready_{false}, coming_down_{false}, started_{false}, asking_{false};
  rclcpp::Subscription<OperationModeState>::SharedPtr sub_mode_;
  rclcpp::Client<ChangeOperationMode>::SharedPtr engage_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_enable_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_;
  rclcpp::Subscription<RouteState>::SharedPtr sub_route_;
  rclcpp::Subscription<DroneStatus>::SharedPtr sub_drone_;
  rclcpp::Client<DroneCommand>::SharedPtr command_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Client<ClearRoute>::SharedPtr clear_;
  rclcpp::Client<SetWaypointRoute>::SharedPtr set_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MockMissionNode>());
  rclcpp::shutdown();
  return 0;
}
