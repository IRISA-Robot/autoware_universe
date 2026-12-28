// Copyright 2026 azzamwildan462
// SPDX-License-Identifier: Apache-2.0
//
// Holds the robot while the follow manager is dead or hung, and kills a hung one so that launch
// respawns it. The manager in turn does not drive without the heartbeat of this node.

#include <autoware/planning_factor_interface/planning_factor_interface.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_follow_manager_msgs/msg/follow_status.hpp>
#include <autoware_internal_planning_msgs/msg/velocity_limit.hpp>
#include <autoware_internal_planning_msgs/msg/velocity_limit_clear_command.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>

#include <signal.h>

#include <chrono>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <string>

namespace autoware::follow_manager
{
using autoware_follow_manager_msgs::msg::FollowStatus;
using autoware_internal_planning_msgs::msg::VelocityLimit;
using autoware_internal_planning_msgs::msg::VelocityLimitClearCommand;

class FollowWatchdogNode : public rclcpp::Node
{
  using Clock = std::chrono::steady_clock;

public:
  FollowWatchdogNode() : Node("follow_watchdog")
  {
    timeout_ = declare_parameter<double>("timeout", 0.4);
    kill_after_ = declare_parameter<double>("kill_after", 2.0);
    const auto latched = rclcpp::QoS{10}.transient_local();
    pub_limit_ = create_publisher<VelocityLimit>("~/output/velocity_limit", latched);
    pub_clear_ = create_publisher<VelocityLimitClearCommand>("~/output/clear_velocity_limit", latched);
    pub_alive_ = create_publisher<std_msgs::msg::Empty>("~/output/alive", 1);
    pub_holding_ = create_publisher<std_msgs::msg::Bool>("~/output/holding", 1);
    stop_factor_ = std::make_unique<planning_factor_interface::PlanningFactorInterface>(
      this, "follow_watchdog");
    sub_odometry_ = create_subscription<nav_msgs::msg::Odometry>(
      "~/input/odometry", 1,
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr m) { ego_pose_ = m->pose.pose; });
    sub_enable_ = create_subscription<std_msgs::msg::Bool>(
      "~/input/enable", rclcpp::QoS{1}.transient_local(),
      [this](const std_msgs::msg::Bool::ConstSharedPtr m) {
        if (m->data && !enabled_) in_charge_ = Clock::now();
        enabled_ = m->data;
      });
    sub_status_ = create_subscription<FollowStatus>(
      "~/input/status", 1, [this](const FollowStatus::ConstSharedPtr m) {
        pid_ = m->pid;
        heard_ = Clock::now();
        // a manager that does not know yet that it is enabled does not control the speed
        if (m->enabled) in_charge_ = heard_;
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { on_timer(); });
  }

private:
  void on_timer()
  {
    const auto t = Clock::now();
    const auto age = [&t](const Clock::time_point & p) {
      return std::chrono::duration<double>(t - p).count();
    };
    if (age(last_) > 0.5) heard_ = in_charge_ = t;  // we were asleep: old heartbeats say nothing
    last_ = t;
    pub_alive_->publish(std_msgs::msg::Empty{});

    const bool hold = enabled_ && age(in_charge_) > timeout_;
    if (hold) {
      VelocityLimit m;
      m.stamp = now();
      m.max_velocity = 0.0;
      m.sender = "follow_watchdog";
      pub_limit_->publish(m);
    } else if (!holding_ || *holding_) {
      VelocityLimitClearCommand m;
      m.stamp = now();
      m.command = true;
      m.sender = "follow_watchdog";
      pub_clear_->publish(m);
    }
    if (hold && (!holding_ || !*holding_)) {
      RCLCPP_WARN(get_logger(), "follow_manager silent for %.1f s: robot held", age(in_charge_));
    } else if (!hold && holding_ && *holding_) {
      RCLCPP_INFO(get_logger(), "follow_manager is back");
    }
    holding_ = hold;
    std_msgs::msg::Bool b;
    b.data = hold;
    pub_holding_->publish(b);
    if (hold) {  // for the stuck recovery: standing still on purpose
      stop_factor_->add(
        0.0, ego_pose_, autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true, 0.0, 0.0,
        "follow manager silent");
    }
    stop_factor_->publish();

    if (pid_ > 1 && age(heard_) > kill_after_) {
      std::ifstream f("/proc/" + std::to_string(pid_) + "/cmdline", std::ios::binary);
      const std::string cmd{std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
      if (cmd.find("follow_manager_node") != std::string::npos) {
        RCLCPP_ERROR(get_logger(), "killing hung follow_manager %d", pid_);
        ::kill(pid_, SIGKILL);
      }
      pid_ = 0;
    }
  }

  double timeout_, kill_after_;
  bool enabled_{false};
  std::optional<bool> holding_;
  int pid_{0};
  Clock::time_point heard_{Clock::now()}, in_charge_{Clock::now()}, last_{Clock::now()};
  rclcpp::Publisher<VelocityLimit>::SharedPtr pub_limit_;
  rclcpp::Publisher<VelocityLimitClearCommand>::SharedPtr pub_clear_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_alive_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_holding_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_enable_;
  rclcpp::Subscription<FollowStatus>::SharedPtr sub_status_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odometry_;
  geometry_msgs::msg::Pose ego_pose_;
  std::unique_ptr<planning_factor_interface::PlanningFactorInterface> stop_factor_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace autoware::follow_manager

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<autoware::follow_manager::FollowWatchdogNode>());
  rclcpp::shutdown();
  return 0;
}
