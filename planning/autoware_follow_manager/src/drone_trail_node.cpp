// Copyright 2026 azzamwildan462
// SPDX-License-Identifier: Apache-2.0
//
// RViz only: small dots where the drone has been. Recorded while follow is enabled; the dots stay
// when it is disabled and start afresh the next time it is enabled.

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <cmath>
#include <memory>

class DroneTrailNode : public rclcpp::Node
{
public:
  DroneTrailNode() : Node("drone_trail")
  {
    spacing_ = declare_parameter<double>("spacing", 0.1);  // between two dots [m]
    max_points_ = static_cast<size_t>(declare_parameter<int>("max_points", 3000));
    marker_.ns = "drone_trail";
    marker_.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    marker_.pose.orientation.w = 1.0;
    marker_.scale.x = marker_.scale.y = marker_.scale.z =
      declare_parameter<double>("dot_size", 0.05);
    marker_.color.r = 1.0F;
    marker_.color.g = 0.85F;
    marker_.color.b = 0.2F;
    marker_.color.a = 1.0F;

    const auto latched = rclcpp::QoS{1}.transient_local();
    pub_ = create_publisher<visualization_msgs::msg::Marker>("~/output/trail", latched);
    sub_enable_ = create_subscription<std_msgs::msg::Bool>(
      "~/input/enable", latched, [this](const std_msgs::msg::Bool::ConstSharedPtr m) {
        if (m->data && !enabled_) marker_.points.clear();
        enabled_ = m->data;
      });
    sub_pose_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "~/input/drone_pose", rclcpp::QoS{1},
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr m) { on_pose(*m); });
  }

private:
  void on_pose(const geometry_msgs::msg::PoseStamped & m)
  {
    const auto & p = m.pose.position;
    if (!enabled_ || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return;
    auto & dots = marker_.points;
    if (!dots.empty()) {
      const auto & q = dots.back();
      if (std::hypot(p.x - q.x, p.y - q.y, p.z - q.z) < spacing_) return;
    }
    if (dots.size() >= max_points_) dots.erase(dots.begin());
    dots.push_back(p);
    marker_.header = m.header;
    pub_->publish(marker_);
  }

  double spacing_;
  size_t max_points_;
  bool enabled_{false};
  visualization_msgs::msg::Marker marker_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_enable_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DroneTrailNode>());
  rclcpp::shutdown();
  return 0;
}
