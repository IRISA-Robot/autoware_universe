// Copyright 2025 The Autoware Foundation.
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

#include "autoware/simple_planning_simulator/simple_planning_simulator_core.hpp"

#include "autoware/motion_utils/trajectory/trajectory.hpp"
#include "autoware/simple_planning_simulator/vehicle_model/sim_model.hpp"
#include "autoware/simple_planning_simulator/vehicle_model/sim_model_actuation_cmd.hpp"
#include "autoware_utils_geometry/geometry.hpp"
#include "autoware_utils_geometry/msg/covariance.hpp"
#include "autoware_utils_rclcpp/parameter.hpp"
#include "autoware_vehicle_info_utils/vehicle_info_utils.hpp"
#include "rclcpp_components/register_node_macro.hpp"

#include <autoware/lanelet2_utils/nn_search.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>

#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

using namespace std::literals::chrono_literals;

namespace
{
lanelet::Lanelet remove_const(const lanelet::ConstLanelet & const_lanelet)
{
  return lanelet::Lanelet{std::const_pointer_cast<lanelet::LaneletData>(const_lanelet.constData())};
}
}  // namespace

namespace autoware::simulator::simple_planning_simulator
{

autoware_vehicle_msgs::msg::VelocityReport to_velocity_report(
  const std::shared_ptr<SimModelInterface> vehicle_model_ptr)
{
  autoware_vehicle_msgs::msg::VelocityReport velocity;
  velocity.longitudinal_velocity = static_cast<double>(vehicle_model_ptr->getVx());
  velocity.lateral_velocity = 0.0F;
  velocity.heading_rate = static_cast<double>(vehicle_model_ptr->getWz());
  return velocity;
}

nav_msgs::msg::Odometry to_odometry(
  const std::shared_ptr<SimModelInterface> vehicle_model_ptr, const double ego_pitch_angle)
{
  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose.position.x = vehicle_model_ptr->getX();
  odometry.pose.pose.position.y = vehicle_model_ptr->getY();
  odometry.pose.pose.orientation = autoware_utils_geometry::create_quaternion_from_rpy(
    0.0, ego_pitch_angle, vehicle_model_ptr->getYaw());
  odometry.twist.twist.linear.x = vehicle_model_ptr->getVx();
  odometry.twist.twist.angular.z = vehicle_model_ptr->getWz();

  return odometry;
}

autoware_vehicle_msgs::msg::SteeringReport to_steering_report(
  const std::shared_ptr<SimModelInterface> vehicle_model_ptr)
{
  autoware_vehicle_msgs::msg::SteeringReport steer;
  steer.steering_tire_angle = static_cast<double>(vehicle_model_ptr->getSteer());
  return steer;
}

std::vector<geometry_msgs::msg::Point> convert_centerline_to_points(
  const lanelet::Lanelet & lanelet)
{
  std::vector<geometry_msgs::msg::Point> centerline_points;
  for (const auto & point : lanelet.centerline()) {
    geometry_msgs::msg::Point center_point;
    center_point.x = point.basicPoint().x();
    center_point.y = point.basicPoint().y();
    center_point.z = point.basicPoint().z();
    centerline_points.push_back(center_point);
  }
  return centerline_points;
}

SimplePlanningSimulator::SimplePlanningSimulator(const rclcpp::NodeOptions & options)
: Node("simple_planning_simulator", options), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
{
  simulated_frame_id_ = declare_parameter("simulated_frame_id", "base_link");
  origin_frame_id_ = declare_parameter("origin_frame_id", "odom");
  add_measurement_noise_ = declare_parameter("add_measurement_noise", false);
  simulate_motion_ = declare_parameter<bool>("initial_engage_state");
  enable_road_slope_simulation_ = declare_parameter("enable_road_slope_simulation", false);
  enable_pub_steer_ = declare_parameter("enable_pub_steer", true);

  using rclcpp::QoS;
  using std::placeholders::_1;
  using std::placeholders::_2;

  sub_map_ = create_subscription<LaneletMapBin>(
    "input/vector_map", rclcpp::QoS(10).transient_local(),
    std::bind(&SimplePlanningSimulator::on_map, this, _1));
  sub_route_ = create_subscription<LaneletRoute>(
    "input/route", rclcpp::QoS(1).transient_local(),
    std::bind(&SimplePlanningSimulator::on_route, this, _1));
  sub_init_pose_ = create_subscription<PoseWithCovarianceStamped>(
    "input/initialpose", QoS{1}, std::bind(&SimplePlanningSimulator::on_initialpose, this, _1));
  sub_init_twist_ = create_subscription<TwistStamped>(
    "input/initialtwist", QoS{1}, std::bind(&SimplePlanningSimulator::on_initialtwist, this, _1));
  sub_manual_ackermann_cmd_ = create_subscription<Control>(
    "input/manual_ackermann_control_command", QoS{1},
    [this](const Control::ConstSharedPtr msg) { current_manual_ackermann_cmd_ = *msg; });
  sub_gear_cmd_ = create_subscription<GearCommand>(
    "input/gear_command", QoS{1},
    [this](const GearCommand::ConstSharedPtr msg) { current_gear_cmd_ = *msg; });
  sub_manual_gear_cmd_ = create_subscription<GearCommand>(
    "input/manual_gear_command", QoS{1},
    [this](const GearCommand::ConstSharedPtr msg) { current_manual_gear_cmd_ = *msg; });
  sub_turn_indicators_cmd_ = create_subscription<TurnIndicatorsCommand>(
    "input/turn_indicators_command", QoS{1},
    std::bind(&SimplePlanningSimulator::on_turn_indicators_cmd, this, _1));
  sub_hazard_lights_cmd_ = create_subscription<HazardLightsCommand>(
    "input/hazard_lights_command", QoS{1},
    std::bind(&SimplePlanningSimulator::on_hazard_lights_cmd, this, _1));
  sub_trajectory_ = create_subscription<Trajectory>(
    "input/trajectory", QoS{1}, std::bind(&SimplePlanningSimulator::on_trajectory, this, _1));

  srv_mode_req_ = create_service<ControlModeCommand>(
    "input/control_mode_request",
    std::bind(&SimplePlanningSimulator::on_control_mode_request, this, _1, _2));

  // TODO(Horibe): should be replaced by mode_request. Keep for the backward compatibility.
  sub_engage_ = create_subscription<Engage>(
    "input/engage", rclcpp::QoS{1}, std::bind(&SimplePlanningSimulator::on_engage, this, _1));

  // Determine input command type based on vehicle_model_type
  // NOTE:
  // Initial value must be set to current_input_command_ with the correct type.
  // If not, the vehicle_model will not be updated, and it will die when publishing the state.
  const auto vehicle_model_type_str = declare_parameter("vehicle_model_type", "IDEAL_STEER_VEL");
  if (vehicle_model_type_str.find("ACTUATION_CMD") != std::string::npos) {
    current_input_command_ = ActuationCommandStamped();
    sub_actuation_cmd_ = create_subscription<ActuationCommandStamped>(
      "input/actuation_command", QoS{1},
      [this](const ActuationCommandStamped::ConstSharedPtr msg) { current_input_command_ = *msg; });
  } else {  // default command type is ACKERMANN
    current_input_command_ = Control();
    sub_ackermann_cmd_ = create_subscription<Control>(
      "input/ackermann_control_command", QoS{1},
      [this](const Control::ConstSharedPtr msg) { current_input_command_ = *msg; });
  }

  pub_control_mode_report_ =
    create_publisher<ControlModeReport>("output/control_mode_report", QoS{1});
  pub_gear_report_ = create_publisher<GearReport>("output/gear_report", QoS{1});
  pub_turn_indicators_report_ =
    create_publisher<TurnIndicatorsReport>("output/turn_indicators_report", QoS{1});
  pub_hazard_lights_report_ =
    create_publisher<HazardLightsReport>("output/hazard_lights_report", QoS{1});
  pub_current_pose_ = create_publisher<PoseWithCovarianceStamped>("output/pose", QoS{1});
  pub_velocity_ = create_publisher<VelocityReport>("output/twist", QoS{1});
  pub_odom_ = create_publisher<Odometry>("output/odometry", QoS{1});
  pub_acc_ = create_publisher<AccelWithCovarianceStamped>("output/acceleration", QoS{1});
  pub_imu_ = create_publisher<Imu>("output/imu", QoS{1});
  pub_tf_ = create_publisher<tf2_msgs::msg::TFMessage>("/tf", QoS{1});
  pub_actuation_status_ =
    create_publisher<ActuationStatusStamped>("output/actuation_status", QoS{1});
  if (enable_pub_steer_) {
    pub_steer_ = create_publisher<SteeringReport>("output/steering", QoS{1});
  }

  /* set param callback */
  set_param_res_ = this->add_on_set_parameters_callback(
    std::bind(&SimplePlanningSimulator::on_parameter, this, _1));

  timer_sampling_time_ms_ = static_cast<uint32_t>(declare_parameter("timer_sampling_time_ms", 25));
  on_timer_ = rclcpp::create_timer(
    this, get_clock(), std::chrono::milliseconds(timer_sampling_time_ms_),
    std::bind(&SimplePlanningSimulator::on_timer, this));

  tier4_api_utils::ServiceProxyNodeInterface proxy(this);
  group_api_service_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  srv_set_pose_ = proxy.create_service<tier4_external_api_msgs::srv::InitializePose>(
    "/api/simulator/set/pose", std::bind(&SimplePlanningSimulator::on_set_pose, this, _1, _2),
    rmw_qos_profile_services_default, group_api_service_);

  // set vehicle model type
  initialize_vehicle_model(vehicle_model_type_str);

  // set initialize source
  const auto initialize_source = declare_parameter("initialize_source", "INITIAL_POSE_TOPIC");
  RCLCPP_DEBUG(this->get_logger(), "initialize_source : %s", initialize_source.c_str());
  if (initialize_source == "ORIGIN") {
    Pose p;
    p.orientation.w = 1.0;          // yaw = 0
    set_initial_state(p, Twist{});  // initialize with 0 for all variables
  } else if (initialize_source == "INITIAL_POSE_TOPIC") {
    // initialpose sub already exists. Do nothing.
  }

  // measurement noise
  {
    std::random_device seed;
    auto & m = measurement_noise_;
    m.rand_engine_ = std::make_shared<std::mt19937>(seed());
    double pos_noise_stddev = declare_parameter("pos_noise_stddev", 1e-2);
    double vel_noise_stddev = declare_parameter("vel_noise_stddev", 1e-2);
    double rpy_noise_stddev = declare_parameter("rpy_noise_stddev", 1e-4);
    double steer_noise_stddev = declare_parameter("steer_noise_stddev", 1e-4);
    m.pos_dist_ = std::make_shared<std::normal_distribution<>>(0.0, pos_noise_stddev);
    m.vel_dist_ = std::make_shared<std::normal_distribution<>>(0.0, vel_noise_stddev);
    m.rpy_dist_ = std::make_shared<std::normal_distribution<>>(0.0, rpy_noise_stddev);
    m.steer_dist_ = std::make_shared<std::normal_distribution<>>(0.0, steer_noise_stddev);

    x_stddev_ = declare_parameter("x_stddev", 0.0001);
    y_stddev_ = declare_parameter("y_stddev", 0.0001);
  }

  // localization error
  if (declare_parameter("localization_error.enable", false)) {
    const auto four = [this](const char * name) {
      const auto v = declare_parameter<std::vector<double>>(name);
      if (v.size() != 4) throw std::invalid_argument(std::string(name) + " needs 4 values");
      return LocalizationError::Four{v[0], v[1], v[2], v[3]};
    };
    const auto seed = declare_parameter<int64_t>("localization_error.seed", 0);
    localization_error_.emplace(
      four("localization_error.standing"), four("localization_error.driving"),
      seed ? static_cast<uint32_t>(seed) : std::random_device{}());
    pub_true_odom_ = create_publisher<Odometry>("~/output/true_odometry", QoS{1});
  }

  // control mode
  current_control_mode_.mode = ControlModeReport::AUTONOMOUS;
  current_manual_gear_cmd_.command = GearCommand::PARK;

  initialize_steering_mode_mock();
}

// [STEERING-MODE-MOCK 2026-11-05] The gama v2 chassis can spin in place after switching its
// steering mode to HOLONOMIC (4).  The planning simulator mocks that switch so the turn-in-place
// executor can be exercised in simulation.  Off by default: with enable=false nothing is
// subscribed or published and the simulator behaves exactly as before.
void SimplePlanningSimulator::initialize_steering_mode_mock()
{
  const bool enable = declare_parameter("steering_mode_mock.enable", false);
  SteeringModeMockConfig config;
  config.driving_mode =
    static_cast<uint8_t>(declare_parameter<int64_t>("steering_mode_mock.driving_mode", 2));
  config.mode_switch_time_s = declare_parameter("steering_mode_mock.mode_switch_time_s", 1.5);
  config.max_yaw_rate = declare_parameter("steering_mode_mock.max_yaw_rate", 1.0);
  config.max_yaw_acc = declare_parameter("steering_mode_mock.max_yaw_acc", 2.0);
  config.fail_switch = declare_parameter("steering_mode_mock.fail_switch", false);
  if (!enable) {
    return;
  }

  steering_mode_mock_ = std::make_unique<SteeringModeMock>(config);
  sub_steering_mode_ = create_subscription<std_msgs::msg::UInt8>(
    "input/steering_mode", rclcpp::QoS{1},
    [this](const std_msgs::msg::UInt8::ConstSharedPtr msg) { pending_steering_mode_ = msg->data; });
  sub_holonomic_twist_ = create_subscription<Twist>(
    "input/holonomic_twist", rclcpp::QoS{1}, [this](const Twist::ConstSharedPtr msg) {
      steering_mode_mock_->set_yaw_rate_command(msg->angular.z, get_clock()->now().seconds());
    });
  pub_steering_mode_feedback_ =
    create_publisher<SteeringModeFeedback>("output/steering_mode_feedback", rclcpp::QoS{1});
  RCLCPP_INFO(
    get_logger(),
    "[STEERING-MODE-MOCK] enabled: driving_mode=%u switch_time=%.2fs max_yaw_rate=%.2f "
    "max_yaw_acc=%.2f fail_switch=%s",
    config.driving_mode, config.mode_switch_time_s, config.max_yaw_rate, config.max_yaw_acc,
    config.fail_switch ? "true" : "false");
}

void SimplePlanningSimulator::initialize_vehicle_model(const std::string & vehicle_model_type_str)
{
  const double vel_lim = declare_parameter("vel_lim", 50.0);
  const double vel_rate_lim = declare_parameter("vel_rate_lim", 7.0);
  const double steer_lim = declare_parameter("steer_lim", 1.0);
  const double steer_rate_lim = declare_parameter("steer_rate_lim", 5.0);
  const double acc_time_delay = declare_parameter("acc_time_delay", 0.1);
  const double acc_time_constant = declare_parameter("acc_time_constant", 0.1);
  const double vel_time_delay = declare_parameter("vel_time_delay", 0.25);
  const double vel_time_constant = declare_parameter("vel_time_constant", 0.5);
  const double steer_time_delay = declare_parameter("steer_time_delay", 0.24);
  const double steer_time_constant = declare_parameter("steer_time_constant", 0.27);
  const double steer_dead_band = declare_parameter("steer_dead_band", 0.0);
  const double steer_bias = declare_parameter("steer_bias", 0.0);

  const double debug_acc_scaling_factor = declare_parameter("debug_acc_scaling_factor", 1.0);
  const double debug_steer_scaling_factor = declare_parameter("debug_steer_scaling_factor", 1.0);
  const auto vehicle_info = autoware::vehicle_info_utils::VehicleInfoUtils(*this).getVehicleInfo();
  const double wheelbase = vehicle_info.wheel_base_m;

  std::vector<std::string> model_module_paths = declare_parameter<std::vector<std::string>>(
    "model_module_paths", std::vector<std::string>({""}));
  std::vector<std::string> model_param_paths = declare_parameter<std::vector<std::string>>(
    "model_param_paths", std::vector<std::string>({""}));
  std::vector<std::string> model_class_names = declare_parameter<std::vector<std::string>>(
    "model_class_names", std::vector<std::string>({""}));

  if (vehicle_model_type_str == "IDEAL_STEER_VEL") {
    vehicle_model_type_ = VehicleModelType::IDEAL_STEER_VEL;
    vehicle_model_ptr_ = std::make_shared<SimModelIdealSteerVel>(wheelbase);
  } else if (vehicle_model_type_str == "IDEAL_STEER_ACC") {
    vehicle_model_type_ = VehicleModelType::IDEAL_STEER_ACC;
    vehicle_model_ptr_ = std::make_shared<SimModelIdealSteerAcc>(wheelbase);
  } else if (vehicle_model_type_str == "IDEAL_STEER_ACC_GEARED") {
    vehicle_model_type_ = VehicleModelType::IDEAL_STEER_ACC_GEARED;
    vehicle_model_ptr_ = std::make_shared<SimModelIdealSteerAccGeared>(wheelbase);
  } else if (vehicle_model_type_str == "DELAY_STEER_VEL") {
    vehicle_model_type_ = VehicleModelType::DELAY_STEER_VEL;
    vehicle_model_ptr_ = std::make_shared<SimModelDelaySteerVel>(
      vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheelbase, timer_sampling_time_ms_ / 1000.0,
      vel_time_delay, vel_time_constant, steer_time_delay, steer_time_constant, steer_dead_band,
      steer_bias);
  } else if (vehicle_model_type_str == "DELAY_STEER_ACC") {
    vehicle_model_type_ = VehicleModelType::DELAY_STEER_ACC;
    vehicle_model_ptr_ = std::make_shared<SimModelDelaySteerAcc>(
      vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheelbase, timer_sampling_time_ms_ / 1000.0,
      acc_time_delay, acc_time_constant, steer_time_delay, steer_time_constant, steer_dead_band,
      steer_bias, debug_acc_scaling_factor, debug_steer_scaling_factor);
  } else if (vehicle_model_type_str == "DELAY_STEER_ACC_GEARED") {
    vehicle_model_type_ = VehicleModelType::DELAY_STEER_ACC_GEARED;
    vehicle_model_ptr_ = std::make_shared<SimModelDelaySteerAccGeared>(
      vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheelbase, timer_sampling_time_ms_ / 1000.0,
      acc_time_delay, acc_time_constant, steer_time_delay, steer_time_constant, steer_dead_band,
      steer_bias, debug_acc_scaling_factor, debug_steer_scaling_factor);
  } else if (vehicle_model_type_str == "DELAY_STEER_ACC_GEARED_WO_FALL_GUARD") {
    vehicle_model_type_ = VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD;
    vehicle_model_ptr_ = std::make_shared<SimModelDelaySteerAccGearedWoFallGuard>(
      vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheelbase, timer_sampling_time_ms_ / 1000.0,
      acc_time_delay, acc_time_constant, steer_time_delay, steer_time_constant, steer_dead_band,
      steer_bias, debug_acc_scaling_factor, debug_steer_scaling_factor);
  } else if (vehicle_model_type_str == "DELAY_STEER_MAP_ACC_GEARED") {
    vehicle_model_type_ = VehicleModelType::DELAY_STEER_MAP_ACC_GEARED;
    const std::string acceleration_map_path =
      declare_parameter<std::string>("acceleration_map_path");
    if (!std::filesystem::exists(acceleration_map_path)) {
      throw std::runtime_error(
        "`acceleration_map_path` parameter is necessary for `DELAY_STEER_MAP_ACC_GEARED` simulator "
        "model, but " +
        acceleration_map_path +
        " does not exist. Please confirm that the parameter is set correctly in "
        "{simulator_model.param.yaml}.");
    }
    vehicle_model_ptr_ = std::make_shared<SimModelDelaySteerMapAccGeared>(
      vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheelbase, timer_sampling_time_ms_ / 1000.0,
      acc_time_delay, acc_time_constant, steer_time_delay, steer_time_constant, steer_bias,
      acceleration_map_path);
  } else if (vehicle_model_type_str == "LEARNED_STEER_VEL") {
    vehicle_model_type_ = VehicleModelType::LEARNED_STEER_VEL;

    vehicle_model_ptr_ = std::make_shared<SimModelLearnedSteerVel>(
      timer_sampling_time_ms_ / 1000.0, model_module_paths, model_param_paths, model_class_names);
  } else if (vehicle_model_type_str.find("ACTUATION_CMD") != std::string::npos) {
    // time delay
    const double accel_time_delay = declare_parameter<double>("accel_time_delay");
    const double accel_time_constant = declare_parameter<double>("accel_time_constant");
    const double brake_time_delay = declare_parameter<double>("brake_time_delay");
    const double brake_time_constant = declare_parameter<double>("brake_time_constant");

    // command conversion flag
    const bool convert_accel_cmd = declare_parameter<bool>("convert_accel_cmd");
    const bool convert_brake_cmd = declare_parameter<bool>("convert_brake_cmd");

    // actuation conversion map
    const std::string accel_map_path = declare_parameter<std::string>("accel_map_path");
    const std::string brake_map_path = declare_parameter<std::string>("brake_map_path");

    if (vehicle_model_type_str == "ACTUATION_CMD") {
      vehicle_model_type_ = VehicleModelType::ACTUATION_CMD;
      vehicle_model_ptr_ = std::make_shared<SimModelActuationCmd>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheelbase,
        timer_sampling_time_ms_ / 1000.0, accel_time_delay, accel_time_constant, brake_time_delay,
        brake_time_constant, steer_time_delay, steer_time_constant, steer_bias, convert_accel_cmd,
        convert_brake_cmd, accel_map_path, brake_map_path);
    } else if (vehicle_model_type_str == "ACTUATION_CMD_VGR") {
      vehicle_model_type_ = VehicleModelType::ACTUATION_CMD_VGR;
      const double vgr_coef_a = declare_parameter<double>("vgr_coef_a");
      const double vgr_coef_b = declare_parameter<double>("vgr_coef_b");
      const double vgr_coef_c = declare_parameter<double>("vgr_coef_c");
      vehicle_model_ptr_ = std::make_shared<SimModelActuationCmdVGR>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheelbase,
        timer_sampling_time_ms_ / 1000.0, accel_time_delay, accel_time_constant, brake_time_delay,
        brake_time_constant, steer_time_delay, steer_time_constant, steer_bias, convert_accel_cmd,
        convert_brake_cmd, accel_map_path, brake_map_path, vgr_coef_a, vgr_coef_b, vgr_coef_c);
    } else if (vehicle_model_type_str == "ACTUATION_CMD_MECHANICAL") {
      vehicle_model_type_ = VehicleModelType::ACTUATION_CMD_MECHANICAL;
      const double vgr_coef_a = declare_parameter<double>("vgr_coef_a");
      const double vgr_coef_b = declare_parameter<double>("vgr_coef_b");
      const double vgr_coef_c = declare_parameter<double>("vgr_coef_c");

      const MechanicalParams mechanical_params = std::invoke([this]() -> MechanicalParams {
        const std::string ns = "mechanical_params.";
        MechanicalParams p;
        p.kp = declare_parameter<double>(ns + "kp");
        p.ki = declare_parameter<double>(ns + "ki");
        p.kd = declare_parameter<double>(ns + "kd");
        p.ff_gain = declare_parameter<double>(ns + "ff_gain");
        p.angle_limit = declare_parameter<double>(ns + "angle_limit");
        p.rate_limit = declare_parameter<double>(ns + "rate_limit");
        p.dead_zone_threshold = declare_parameter<double>(ns + "dead_zone_threshold");
        p.poly_a = declare_parameter<double>(ns + "poly_a");
        p.poly_b = declare_parameter<double>(ns + "poly_b");
        p.poly_c = declare_parameter<double>(ns + "poly_c");
        p.poly_d = declare_parameter<double>(ns + "poly_d");
        p.poly_e = declare_parameter<double>(ns + "poly_e");
        p.poly_f = declare_parameter<double>(ns + "poly_f");
        p.poly_g = declare_parameter<double>(ns + "poly_g");
        p.poly_h = declare_parameter<double>(ns + "poly_h");
        p.inertia = declare_parameter<double>(ns + "inertia");
        p.damping = declare_parameter<double>(ns + "damping");
        p.stiffness = declare_parameter<double>(ns + "stiffness");
        p.friction = declare_parameter<double>(ns + "friction");
        p.steering_torque_limit = declare_parameter<double>(ns + "steering_torque_limit");
        p.torque_delay_time = declare_parameter<double>(ns + "torque_delay_time");
        return p;
      });
      vehicle_model_ptr_ = std::make_shared<SimModelActuationCmdMechanical>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheelbase,
        timer_sampling_time_ms_ / 1000.0, accel_time_delay, accel_time_constant, brake_time_delay,
        brake_time_constant, steer_time_delay, steer_time_constant, steer_bias, convert_accel_cmd,
        convert_brake_cmd, accel_map_path, brake_map_path, vgr_coef_a, vgr_coef_b, vgr_coef_c,
        mechanical_params);
    } else if (vehicle_model_type_str == "ACTUATION_CMD_STEER_MAP") {
      vehicle_model_type_ = VehicleModelType::ACTUATION_CMD_STEER_MAP;
      const std::string steer_map_path = declare_parameter<std::string>("steer_map_path");
      vehicle_model_ptr_ = std::make_shared<SimModelActuationCmdSteerMap>(
        vel_lim, steer_lim, vel_rate_lim, steer_rate_lim, wheelbase,
        timer_sampling_time_ms_ / 1000.0, accel_time_delay, accel_time_constant, brake_time_delay,
        brake_time_constant, steer_time_delay, steer_time_constant, steer_bias, convert_accel_cmd,
        convert_brake_cmd, accel_map_path, brake_map_path, steer_map_path);
    } else {
      throw std::invalid_argument(
        "Invalid ACTUATION_CMD vehicle_model_type: " + vehicle_model_type_str);
    }
  } else {
    throw std::invalid_argument("Invalid vehicle_model_type: " + vehicle_model_type_str);
  }
}

rcl_interfaces::msg::SetParametersResult SimplePlanningSimulator::on_parameter(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";

  try {
    autoware_utils_rclcpp::update_param(parameters, "x_stddev", x_stddev_);
    autoware_utils_rclcpp::update_param(parameters, "y_stddev", y_stddev_);
    // [STEERING-MODE-MOCK 2026-11-05] fault injection can be toggled at runtime.
    bool fail_switch = false;
    if (
      steering_mode_mock_ && autoware_utils_rclcpp::update_param(
                               parameters, "steering_mode_mock.fail_switch", fail_switch)) {
      steering_mode_mock_->set_fail_switch(fail_switch);
    }
  } catch (const rclcpp::exceptions::InvalidParameterTypeException & e) {
    result.successful = false;
    result.reason = e.what();
  }

  return result;
}

double SimplePlanningSimulator::calculate_ego_pitch() const
{
  const double ego_x = vehicle_model_ptr_->getX();
  const double ego_y = vehicle_model_ptr_->getY();
  const double ego_yaw = vehicle_model_ptr_->getYaw();

  geometry_msgs::msg::Pose ego_pose;
  ego_pose.position.x = ego_x;
  ego_pose.position.y = ego_y;
  ego_pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(ego_yaw);

  // calculate prev/next point of lanelet centerline nearest to ego pose.
  auto opt = autoware::experimental::lanelet2_utils::get_closest_lanelet_within_constraint(
    road_lanelets_, ego_pose, 2.0, std::numeric_limits<double>::max());
  if (!opt.has_value()) {
    return 0.0;
  }
  lanelet::Lanelet ego_lanelet = remove_const(*opt);
  const auto centerline_points = convert_centerline_to_points(ego_lanelet);
  const size_t ego_seg_idx =
    autoware::motion_utils::findNearestSegmentIndex(centerline_points, ego_pose.position);

  const auto & prev_point = centerline_points.at(ego_seg_idx);
  const auto & next_point = centerline_points.at(ego_seg_idx + 1);

  // calculate ego yaw angle on lanelet coordinates
  const double lanelet_yaw = std::atan2(next_point.y - prev_point.y, next_point.x - prev_point.x);
  const double ego_yaw_against_lanelet = ego_yaw - lanelet_yaw;

  // calculate ego pitch angle considering ego yaw.
  const double diff_z = next_point.z - prev_point.z;
  const double diff_xy = std::hypot(next_point.x - prev_point.x, next_point.y - prev_point.y) /
                         std::cos(ego_yaw_against_lanelet);
  const bool reverse_sign = std::cos(ego_yaw_against_lanelet) < 0.0;
  const double ego_pitch_angle =
    reverse_sign ? -std::atan2(-diff_z, -diff_xy) : -std::atan2(diff_z, diff_xy);
  return ego_pitch_angle;
}

void SimplePlanningSimulator::on_timer()
{
  if (!is_initialized_) {
    publish_control_mode_report();
    publish_steering_mode_feedback();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "waiting initialization...");
    return;
  }

  // calculate longitudinal acceleration by slope
  constexpr double gravity_acceleration = -9.81;
  const double ego_pitch_angle = calculate_ego_pitch();
  const double slope_angle = enable_road_slope_simulation_ ? -ego_pitch_angle : 0.0;
  const double acc_by_slope = gravity_acceleration * std::sin(slope_angle);

  // update vehicle dynamics
  {
    const double dt = delta_time_.get_dt(get_clock()->now());

    // [STEERING-MODE-MOCK 2026-11-05] During a mode transition or in HOLONOMIC the Ackermann
    // model is frozen and Control commands are ignored; the mock owns the pose.
    auto mock_action = SteeringModeMock::Action::RUN_MODEL;
    if (steering_mode_mock_) {
      const double now_s = get_clock()->now().seconds();
      if (pending_steering_mode_) {
        const Pose2D current_pose{
          vehicle_model_ptr_->getX(), vehicle_model_ptr_->getY(), vehicle_model_ptr_->getYaw()};
        steering_mode_mock_->request_mode(*pending_steering_mode_, now_s, current_pose);
        pending_steering_mode_.reset();
      }
      mock_action = steering_mode_mock_->step(now_s, simulate_motion_ ? dt : 0.0);
    }

    if (mock_action == SteeringModeMock::Action::HOLD) {
      hold_vehicle_model_for_steering_mode(dt);
    } else {
      if (mock_action == SteeringModeMock::Action::RESUME_FROM_HOLD) {
        // Back in a driving mode: restart the model from the held pose at standstill.
        hold_vehicle_model_for_steering_mode(0.0);
      }

      if (current_control_mode_.mode == ControlModeReport::AUTONOMOUS) {
        vehicle_model_ptr_->setGear(current_gear_cmd_.command);
        set_input(current_input_command_, acc_by_slope);
      } else {
        vehicle_model_ptr_->setGear(current_manual_gear_cmd_.command);
        set_input(current_manual_ackermann_cmd_, acc_by_slope);
      }

      if (simulate_motion_) {
        vehicle_model_ptr_->update(dt);
      }
    }
  }

  // set current state
  const auto prev_odometry = current_odometry_;
  current_odometry_ = to_odometry(vehicle_model_ptr_, ego_pitch_angle);
  current_odometry_.pose.pose.position.z = get_z_pose_from_trajectory(
    current_odometry_.pose.pose.position.x, current_odometry_.pose.pose.position.y, prev_odometry);

  current_velocity_ = to_velocity_report(vehicle_model_ptr_);
  current_steer_ = to_steering_report(vehicle_model_ptr_);

  // [STEERING-MODE-MOCK 2026-11-05] Held: no translation, yaw rate is the mock's spin rate.
  if (is_held_by_steering_mode_mock()) {
    current_odometry_.twist.twist.linear.x = 0.0;
    current_odometry_.twist.twist.angular.z = steering_mode_mock_->yaw_rate();
    current_velocity_.longitudinal_velocity = 0.0;
    current_velocity_.heading_rate = static_cast<float>(steering_mode_mock_->yaw_rate());
  }

  if (add_measurement_noise_) {
    add_measurement_noise(current_odometry_, current_velocity_, current_steer_);
  }

  // add estimate covariance
  {
    using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
    current_odometry_.pose.covariance[COV_IDX::X_X] = x_stddev_;
    current_odometry_.pose.covariance[COV_IDX::Y_Y] = y_stddev_;
  }

  // publish vehicle state
  const Odometry seen =
    localization_error_ ? with_localization_error(current_odometry_) : current_odometry_;
  publish_odometry(seen);
  publish_pose(seen);
  publish_velocity(current_velocity_);
  publish_acceleration();
  publish_imu();

  publish_control_mode_report();
  publish_gear_report();
  publish_turn_indicators_report();
  publish_hazard_lights_report();
  publish_tf(seen);

  if (enable_pub_steer_) {
    publish_steering(current_steer_);
  }

  if (vehicle_model_ptr_->shouldPublishActuationStatus()) {
    publish_actuation_status();
  }

  publish_steering_mode_feedback();
}

void SimplePlanningSimulator::hold_vehicle_model_for_steering_mode(const double dt)
{
  // [STEERING-MODE-MOCK 2026-11-05]
  const auto & held = steering_mode_mock_->held_pose();
  Pose pose;
  pose.position.x = held.x;
  pose.position.y = held.y;
  pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(held.yaw);

  // Step the model with zero commands from standstill so its input delay queues hold zeros by
  // the time driving resumes (otherwise pre-switch commands would replay), then pin it back.
  if (simulate_motion_ && dt > 0.0) {
    set_initial_state(pose, Twist{});
    const InputCommand zero_cmd =
      std::holds_alternative<ActuationCommandStamped>(current_input_command_)
        ? InputCommand{ActuationCommandStamped{}}
        : InputCommand{Control{}};
    set_input(zero_cmd, 0.0);
    vehicle_model_ptr_->update(dt);
  }
  set_initial_state(pose, Twist{});
}

void SimplePlanningSimulator::publish_steering_mode_feedback()
{
  // [STEERING-MODE-MOCK 2026-11-05]
  if (!steering_mode_mock_) {
    return;
  }
  SteeringModeFeedback msg;
  msg.stamp = get_clock()->now();
  msg.mode = steering_mode_mock_->mode();
  msg.target_mode = steering_mode_mock_->target_mode();
  msg.switching = steering_mode_mock_->switching();
  pub_steering_mode_feedback_->publish(msg);
}

void SimplePlanningSimulator::on_map(const LaneletMapBin::ConstSharedPtr msg)
{
  auto lanelet_map_ptr = std::make_shared<lanelet::LaneletMap>();

  lanelet::routing::RoutingGraphPtr routing_graph_ptr;
  lanelet::traffic_rules::TrafficRulesPtr traffic_rules_ptr;
  lanelet::utils::conversion::fromBinMsg(
    *msg, lanelet_map_ptr, &traffic_rules_ptr, &routing_graph_ptr);

  lanelet::ConstLanelets all_lanelets = lanelet::utils::query::laneletLayer(lanelet_map_ptr);
  all_road_lanelets_ = lanelet::utils::query::roadLanelets(all_lanelets);
  rebuild_road_lanelets();
}

void SimplePlanningSimulator::on_route(const LaneletRoute::ConstSharedPtr msg)
{
  std::set<lanelet::Id> ids;
  for (const auto & segment : msg->segments) {
    // Every primitive of the segment, not just the preferred one: the alternatives are
    // lanelets the vehicle is legitimately allowed to be in.
    for (const auto & primitive : segment.primitives) {
      ids.insert(static_cast<lanelet::Id>(primitive.id));
    }
  }
  if (ids.empty() || ids == route_lanelet_ids_) {
    return;
  }
  route_lanelet_ids_ = std::move(ids);
  rebuild_road_lanelets();
}

void SimplePlanningSimulator::rebuild_road_lanelets()
{
  // [ROUTE-PITCH 2026-09-15] calculate_ego_pitch() asks for "the closest lanelet within
  // 2 m" and takes the ground plane -- the slope gravity is then applied along -- from
  // whichever one that is.  On this map several lanelets overlap: measured at ego
  // (-19.90, 34.17), SIX contain the point (109, 137, 161, 196, 206, 223), with
  // centerline headings of 56.5, 137.0, 82.4, -41.5, -33.6 and -123.5 degrees and
  // different z gradients.  Which one wins is then close to arbitrary, and because the
  // pitch formula divides the horizontal run by cos(ego_yaw - lanelet_yaw), picking a
  // lanelet the vehicle is not actually following produces a slope that has nothing to
  // do with the ground it is driving on.  That is not a theoretical concern: it left the
  // robot needing 0.5374 m/s^2 to hold station against a command of 0.5041, and the
  // GEARED model clamps velocity at zero, so it sat still indefinitely.
  //
  // Restricting the candidates to the lanelets the route actually uses makes the choice
  // the intended one.  Until a route arrives there is nothing to filter by, so every
  // road lanelet stays eligible and behaviour is unchanged -- which also keeps the
  // simulator usable with no mission loaded.
  if (route_lanelet_ids_.empty()) {
    road_lanelets_ = all_road_lanelets_;
    return;
  }

  lanelet::ConstLanelets filtered;
  for (const auto & lanelet : all_road_lanelets_) {
    if (route_lanelet_ids_.count(lanelet.id()) > 0) {
      filtered.push_back(lanelet);
    }
  }
  if (filtered.empty()) {
    // The route names no lanelet this map has as a road.  Falling back is the only safe
    // answer: an empty list makes calculate_ego_pitch() return 0.0 everywhere, i.e. a
    // perfectly flat world, which would silently hide every slope in the map.
    RCLCPP_WARN(
      get_logger(),
      "route names %zu lanelet(s) but none of them is a road lanelet in this map; "
      "keeping every road lanelet for the pitch calculation",
      route_lanelet_ids_.size());
    road_lanelets_ = all_road_lanelets_;
    return;
  }

  road_lanelets_ = filtered;
  RCLCPP_INFO(
    get_logger(), "ego pitch will be taken from the %zu lanelet(s) the route uses",
    road_lanelets_.size());
}

void SimplePlanningSimulator::on_initialpose(const PoseWithCovarianceStamped::ConstSharedPtr msg)
{
  // save initial pose
  Twist initial_twist;
  PoseStamped initial_pose;
  initial_pose.header = msg->header;
  initial_pose.pose = msg->pose.pose;
  set_initial_state_with_transform(initial_pose, initial_twist);

  initial_pose_ = msg;
  current_odometry_.pose = msg->pose;
}

void SimplePlanningSimulator::on_initialtwist(const TwistStamped::ConstSharedPtr msg)
{
  if (!initial_pose_) return;

  PoseStamped initial_pose;
  initial_pose.header = initial_pose_->header;
  initial_pose.pose = initial_pose_->pose.pose;
  set_initial_state_with_transform(initial_pose, msg->twist);
  initial_twist_ = *msg;
}

void SimplePlanningSimulator::on_set_pose(
  const InitializePose::Request::ConstSharedPtr request,
  const InitializePose::Response::SharedPtr response)
{
  // save initial pose
  Twist initial_twist;
  PoseStamped initial_pose;
  initial_pose.header = request->pose.header;
  initial_pose.pose = request->pose.pose.pose;
  set_initial_state_with_transform(initial_pose, initial_twist);
  response->status = tier4_api_utils::response_success();
}

void SimplePlanningSimulator::set_input(const InputCommand & cmd, const double acc_by_slope)
{
  std::visit(
    [this, acc_by_slope](auto && arg) {
      using T = std::decay_t<decltype(arg)>;
      if constexpr (std::is_same_v<T, Control> || std::is_same_v<T, ActuationCommandStamped>) {
        set_input(arg, acc_by_slope);
      } else {
        throw std::invalid_argument("Invalid input command type");
      }
    },
    cmd);
}

void SimplePlanningSimulator::set_input(
  const ActuationCommandStamped & cmd, const double acc_by_slope)
{
  const auto accel = cmd.actuation.accel_cmd;
  const auto brake = cmd.actuation.brake_cmd;
  const auto steer = cmd.actuation.steer_cmd;
  const auto gear = vehicle_model_ptr_->getGear();

  Eigen::VectorXd input(vehicle_model_ptr_->getDimU());
  input << accel, brake, acc_by_slope, steer, gear;

  // VehicleModelType::ACTUATION_COMMAND
  vehicle_model_ptr_->setInput(input);
}

void SimplePlanningSimulator::set_input(const Control & cmd, const double acc_by_slope)
{
  const auto steer = cmd.lateral.steering_tire_angle;
  const auto vel = cmd.longitudinal.velocity;
  const auto acc_by_cmd = cmd.longitudinal.acceleration;

  using autoware_vehicle_msgs::msg::GearCommand;
  Eigen::VectorXd input(vehicle_model_ptr_->getDimU());
  const auto gear = vehicle_model_ptr_->getGear();

  // NOTE: `acc_by_cmd` (Control.longitudinal.acceleration) is published by
  // autoware_pid_longitudinal_controller as a gear-relative quantity: always positive to
  // accelerate in the current direction of travel, regardless of gear (see
  // PidLongitudinalController::applyVelocityFeedback / applySlopeCompensation, both explicitly
  // documented "Acceleration command is always positive ... even if the ego drives backward").
  // The REVERSE branch below must therefore negate it to convert to the frame/body-signed
  // acceleration this vehicle model's VX (see calcModel()) is integrated in.
  //
  // `acc_by_slope`, by contrast, is already frame/body-signed: calculate_ego_pitch() computes it
  // relative to the vehicle's own nose (yaw) direction, independent of gear, so it must NOT be
  // negated here -- for FORWARD it is simply added.
  //
  // However, the controller's OWN slope pre-compensation (applySlopeCompensation) estimates pitch
  // along the trajectory's direction-of-travel (not the vehicle's nose), and for REVERSE flips its
  // sign relative to that estimate. When the vehicle's nose does not match the direction of
  // travel (which is *always* true in reverse -- and doubly so when reverse_lane_follow drives an
  // inverted lanelet backward), that controller-side compensation ends up in the SAME frame-signed
  // direction as this simulator's own `acc_by_slope`, rather than the opposite. Since acc_by_cmd
  // already carries that (same-signed) compensation baked in, adding acc_by_slope again on top (as
  // the old `-acc_by_cmd + acc_by_slope` did) double-counts it and can flip combined_acc positive
  // while gear==REVERSE, which permanently latches the hard VX>0 safety guard in
  // updateStateWithGear() (freeze-in-a-loop). Subtracting acc_by_slope here instead cancels that
  // double-count and was verified live (see [SLOPE-DEBUG]/[SLOPE-DEBUG-CTRL] traces) to keep VX
  // negative during a real reverse-lane-follow descent/ascent on a sloped map, matching the
  // FORWARD branch's cancellation behavior.
  const float combined_acc = [&] {
    if (gear == GearCommand::NONE) {
      return 0.0;
    } else if (gear == GearCommand::REVERSE || gear == GearCommand::REVERSE_2) {
      return -acc_by_cmd - acc_by_slope;
    } else {
      return acc_by_cmd + acc_by_slope;
    }
  }();

  if (
    vehicle_model_type_ == VehicleModelType::IDEAL_STEER_VEL ||
    vehicle_model_type_ == VehicleModelType::DELAY_STEER_VEL ||
    vehicle_model_type_ == VehicleModelType::LEARNED_STEER_VEL) {
    input << vel, steer;
  } else if (  // NOLINT
    vehicle_model_type_ == VehicleModelType::IDEAL_STEER_ACC ||
    vehicle_model_type_ == VehicleModelType::DELAY_STEER_ACC) {  // NOLINT
    input << combined_acc, steer;
  } else if (  // NOLINT
    vehicle_model_type_ == VehicleModelType::IDEAL_STEER_ACC_GEARED ||
    vehicle_model_type_ == VehicleModelType::DELAY_STEER_ACC_GEARED ||
    vehicle_model_type_ == VehicleModelType::DELAY_STEER_MAP_ACC_GEARED) {
    input << combined_acc, steer;
  } else if (  // NOLINT
    vehicle_model_type_ == VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD) {
    input << acc_by_cmd, gear, acc_by_slope, steer;
  }
  vehicle_model_ptr_->setInput(input);
}

void SimplePlanningSimulator::on_turn_indicators_cmd(
  const TurnIndicatorsCommand::ConstSharedPtr msg)
{
  current_turn_indicators_cmd_ptr_ = msg;
}

void SimplePlanningSimulator::on_hazard_lights_cmd(const HazardLightsCommand::ConstSharedPtr msg)
{
  current_hazard_lights_cmd_ptr_ = msg;
}

void SimplePlanningSimulator::on_trajectory(const Trajectory::ConstSharedPtr msg)
{
  current_trajectory_ptr_ = msg;
}

void SimplePlanningSimulator::on_engage(const Engage::ConstSharedPtr msg)
{
  simulate_motion_ = msg->engage;
}

void SimplePlanningSimulator::on_control_mode_request(
  const ControlModeCommand::Request::ConstSharedPtr request,
  const ControlModeCommand::Response::SharedPtr response)
{
  const auto m = request->mode;
  if (m == ControlModeCommand::Request::MANUAL) {
    current_control_mode_.mode = ControlModeReport::MANUAL;
    response->success = true;
  } else if (m == ControlModeCommand::Request::AUTONOMOUS) {
    current_control_mode_.mode = ControlModeReport::AUTONOMOUS;
    response->success = true;
  } else {  // not supported
    response->success = false;
    RCLCPP_ERROR(this->get_logger(), "Requested mode not supported");
  }
  return;
}

void SimplePlanningSimulator::add_measurement_noise(
  Odometry & odom, VelocityReport & vel, SteeringReport & steer) const
{
  auto & n = measurement_noise_;
  odom.pose.pose.position.x += (*n.pos_dist_)(*n.rand_engine_);
  odom.pose.pose.position.y += (*n.pos_dist_)(*n.rand_engine_);
  const auto velocity_noise = (*n.vel_dist_)(*n.rand_engine_);
  odom.twist.twist.linear.x += velocity_noise;
  double yaw = tf2::getYaw(odom.pose.pose.orientation);
  yaw += static_cast<float>((*n.rpy_dist_)(*n.rand_engine_));
  odom.pose.pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(yaw);

  vel.longitudinal_velocity += static_cast<double>(velocity_noise);

  steer.steering_tire_angle += static_cast<double>((*n.steer_dist_)(*n.rand_engine_));
}

Odometry SimplePlanningSimulator::with_localization_error(const Odometry & odometry)
{
  Odometry truth = odometry;
  truth.header.frame_id = origin_frame_id_;
  truth.header.stamp = get_clock()->now();
  truth.child_frame_id = "true_" + simulated_frame_id_;
  pub_true_odom_->publish(truth);
  tf2_msgs::msg::TFMessage tf;
  tf.transforms.resize(1);
  tf.transforms[0].header = truth.header;
  tf.transforms[0].child_frame_id = truth.child_frame_id;
  tf.transforms[0].transform.translation.x = truth.pose.pose.position.x;
  tf.transforms[0].transform.translation.y = truth.pose.pose.position.y;
  tf.transforms[0].transform.translation.z = truth.pose.pose.position.z;
  tf.transforms[0].transform.rotation = truth.pose.pose.orientation;
  pub_tf_->publish(tf);

  const auto e =
    localization_error_->update(1e-3 * timer_sampling_time_ms_, odometry.twist.twist.linear.x);
  Odometry seen = odometry;
  auto & pose = seen.pose.pose;
  const double yaw = tf2::getYaw(pose.orientation);
  pose.position.x += e[0] * std::cos(yaw) - e[1] * std::sin(yaw);
  pose.position.y += e[0] * std::sin(yaw) + e[1] * std::cos(yaw);
  pose.position.z += e[2];
  tf2::Quaternion q;
  tf2::fromMsg(pose.orientation, q);
  tf2::Quaternion turn;
  turn.setRPY(0.0, 0.0, e[3]);
  pose.orientation = tf2::toMsg(turn * q);
  return seen;
}

void SimplePlanningSimulator::set_initial_state_with_transform(
  const PoseStamped & pose_stamped, const Twist & twist)
{
  auto transform = get_transform_msg(origin_frame_id_, pose_stamped.header.frame_id);
  Pose pose;
  pose.position.x = pose_stamped.pose.position.x + transform.transform.translation.x;
  pose.position.y = pose_stamped.pose.position.y + transform.transform.translation.y;
  pose.position.z = pose_stamped.pose.position.z + transform.transform.translation.z;
  pose.orientation = pose_stamped.pose.orientation;
  // [STEERING-MODE-MOCK 2026-11-05] a teleport while held moves the held pose too.
  if (is_held_by_steering_mode_mock()) {
    steering_mode_mock_->set_held_pose(
      Pose2D{pose.position.x, pose.position.y, tf2::getYaw(pose.orientation)});
  }
  set_initial_state(pose, twist);
}

void SimplePlanningSimulator::set_initial_state(const Pose & pose, const Twist & twist)
{
  const double x = pose.position.x;
  const double y = pose.position.y;
  const double yaw = tf2::getYaw(pose.orientation);
  const double yaw_rate = 0.0;
  const double vx = twist.linear.x;
  const double vy = 0.0;
  const double steer = 0.0;
  const double accx = 0.0;

  Eigen::VectorXd state(vehicle_model_ptr_->getDimX());

  if (vehicle_model_type_ == VehicleModelType::IDEAL_STEER_VEL) {
    state << x, y, yaw;
  } else if (  // NOLINT
    vehicle_model_type_ == VehicleModelType::IDEAL_STEER_ACC ||
    vehicle_model_type_ == VehicleModelType::IDEAL_STEER_ACC_GEARED) {
    state << x, y, yaw, vx;
  } else if (  // NOLINT
    vehicle_model_type_ == VehicleModelType::DELAY_STEER_VEL) {
    state << x, y, yaw, vx, steer;
  } else if (vehicle_model_type_ == VehicleModelType::LEARNED_STEER_VEL) {
    state << x, y, yaw, yaw_rate, vx, vy, steer;
  } else if (  // NOLINT
    vehicle_model_type_ == VehicleModelType::DELAY_STEER_ACC ||
    vehicle_model_type_ == VehicleModelType::DELAY_STEER_ACC_GEARED ||
    vehicle_model_type_ == VehicleModelType::DELAY_STEER_ACC_GEARED_WO_FALL_GUARD ||
    vehicle_model_type_ == VehicleModelType::DELAY_STEER_MAP_ACC_GEARED ||
    vehicle_model_type_ == VehicleModelType::ACTUATION_CMD ||
    vehicle_model_type_ == VehicleModelType::ACTUATION_CMD_VGR ||
    vehicle_model_type_ == VehicleModelType::ACTUATION_CMD_MECHANICAL ||
    vehicle_model_type_ == VehicleModelType::ACTUATION_CMD_STEER_MAP) {
    state << x, y, yaw, vx, steer, accx;
  }
  vehicle_model_ptr_->setState(state);

  is_initialized_ = true;
}

double SimplePlanningSimulator::get_z_pose_from_trajectory(
  const double x, const double y, const Odometry & prev_odometry)
{
  // calculate closest point on trajectory
  if (!current_trajectory_ptr_) {
    return prev_odometry.pose.pose.position.z;
  }

  const double max_sqrt_dist = std::numeric_limits<double>::max();
  double min_sqrt_dist = max_sqrt_dist;
  size_t index;
  bool found = false;
  for (size_t i = 0; i < current_trajectory_ptr_->points.size(); ++i) {
    const double dist_x = (current_trajectory_ptr_->points.at(i).pose.position.x - x);
    const double dist_y = (current_trajectory_ptr_->points.at(i).pose.position.y - y);
    double sqrt_dist = dist_x * dist_x + dist_y * dist_y;
    if (sqrt_dist < min_sqrt_dist) {
      min_sqrt_dist = sqrt_dist;
      index = i;
      found = true;
    }
  }
  if (found) {
    return current_trajectory_ptr_->points.at(index).pose.position.z;
  }

  return prev_odometry.pose.pose.position.z;
}

TransformStamped SimplePlanningSimulator::get_transform_msg(
  const std::string parent_frame, const std::string child_frame)
{
  TransformStamped transform;
  while (true) {
    try {
      const auto time_point = tf2::TimePoint(std::chrono::milliseconds(0));
      transform = tf_buffer_.lookupTransform(
        parent_frame, child_frame, time_point, tf2::durationFromSec(0.0));
      break;
    } catch (tf2::TransformException & ex) {
      RCLCPP_ERROR(this->get_logger(), "%s", ex.what());
      rclcpp::sleep_for(std::chrono::milliseconds(500));
    }
  }
  return transform;
}

void SimplePlanningSimulator::publish_velocity(const VelocityReport & velocity)
{
  VelocityReport msg = velocity;
  msg.header.stamp = get_clock()->now();
  msg.header.frame_id = simulated_frame_id_;
  pub_velocity_->publish(msg);
}

void SimplePlanningSimulator::publish_odometry(const Odometry & odometry)
{
  Odometry msg = odometry;
  msg.header.frame_id = origin_frame_id_;
  msg.header.stamp = get_clock()->now();
  msg.child_frame_id = simulated_frame_id_;
  pub_odom_->publish(msg);
}

void SimplePlanningSimulator::publish_pose(const Odometry & odometry)
{
  geometry_msgs::msg::PoseWithCovarianceStamped msg;

  msg.pose = odometry.pose;
  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  constexpr auto COV_POS = 0.0225;      // same value as current ndt output
  constexpr auto COV_ANGLE = 0.000625;  // same value as current ndt output
  msg.pose.covariance.at(COV_IDX::X_X) = COV_POS;
  msg.pose.covariance.at(COV_IDX::Y_Y) = COV_POS;
  msg.pose.covariance.at(COV_IDX::Z_Z) = COV_POS;
  msg.pose.covariance.at(COV_IDX::ROLL_ROLL) = COV_ANGLE;
  msg.pose.covariance.at(COV_IDX::PITCH_PITCH) = COV_ANGLE;
  msg.pose.covariance.at(COV_IDX::YAW_YAW) = COV_ANGLE;

  msg.header.frame_id = origin_frame_id_;
  msg.header.stamp = get_clock()->now();
  pub_current_pose_->publish(msg);
}

void SimplePlanningSimulator::publish_steering(const SteeringReport & steer)
{
  SteeringReport msg = steer;
  msg.stamp = get_clock()->now();
  pub_steer_->publish(msg);
}

void SimplePlanningSimulator::publish_acceleration()
{
  AccelWithCovarianceStamped msg;
  msg.header.frame_id = "/base_link";
  msg.header.stamp = get_clock()->now();
  // [STEERING-MODE-MOCK 2026-11-05] the frozen model's last ax is meaningless while held.
  msg.accel.accel.linear.x = is_held_by_steering_mode_mock() ? 0.0 : vehicle_model_ptr_->getAx();
  msg.accel.accel.linear.y = vehicle_model_ptr_->getWz() * vehicle_model_ptr_->getVx();

  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  constexpr auto COV = 0.001;
  msg.accel.covariance.at(COV_IDX::X_X) = COV;          // linear x
  msg.accel.covariance.at(COV_IDX::Y_Y) = COV;          // linear y
  msg.accel.covariance.at(COV_IDX::Z_Z) = COV;          // linear z
  msg.accel.covariance.at(COV_IDX::ROLL_ROLL) = COV;    // angular x
  msg.accel.covariance.at(COV_IDX::PITCH_PITCH) = COV;  // angular y
  msg.accel.covariance.at(COV_IDX::YAW_YAW) = COV;      // angular z
  pub_acc_->publish(msg);
}

void SimplePlanningSimulator::publish_imu()
{
  using COV_IDX = autoware_utils_geometry::xyz_covariance_index::XYZ_COV_IDX;

  sensor_msgs::msg::Imu imu;
  imu.header.frame_id = "base_link";
  imu.header.stamp = now();
  imu.linear_acceleration.x = is_held_by_steering_mode_mock() ? 0.0 : vehicle_model_ptr_->getAx();
  imu.linear_acceleration.y = vehicle_model_ptr_->getWz() * vehicle_model_ptr_->getVx();
  constexpr auto COV = 0.001;
  imu.linear_acceleration_covariance.at(COV_IDX::X_X) = COV;
  imu.linear_acceleration_covariance.at(COV_IDX::Y_Y) = COV;
  imu.linear_acceleration_covariance.at(COV_IDX::Z_Z) = COV;
  imu.angular_velocity = current_odometry_.twist.twist.angular;
  imu.angular_velocity_covariance.at(COV_IDX::X_X) = COV;
  imu.angular_velocity_covariance.at(COV_IDX::Y_Y) = COV;
  imu.angular_velocity_covariance.at(COV_IDX::Z_Z) = COV;
  imu.orientation = current_odometry_.pose.pose.orientation;
  imu.orientation_covariance.at(COV_IDX::X_X) = COV;
  imu.orientation_covariance.at(COV_IDX::Y_Y) = COV;
  imu.orientation_covariance.at(COV_IDX::Z_Z) = COV;
  pub_imu_->publish(imu);
}

void SimplePlanningSimulator::publish_control_mode_report()
{
  current_control_mode_.stamp = get_clock()->now();
  pub_control_mode_report_->publish(current_control_mode_);
}

void SimplePlanningSimulator::publish_gear_report()
{
  GearReport msg;
  msg.stamp = get_clock()->now();
  msg.report = vehicle_model_ptr_->getGear();
  pub_gear_report_->publish(msg);
}

void SimplePlanningSimulator::publish_turn_indicators_report()
{
  if (!current_turn_indicators_cmd_ptr_) {
    return;
  }
  TurnIndicatorsReport msg;
  msg.stamp = get_clock()->now();
  if (current_turn_indicators_cmd_ptr_->command == TurnIndicatorsCommand::NO_COMMAND) {
    msg.report = TurnIndicatorsReport::DISABLE;
  } else {
    msg.report = current_turn_indicators_cmd_ptr_->command;
  }
  pub_turn_indicators_report_->publish(msg);
}

void SimplePlanningSimulator::publish_hazard_lights_report()
{
  if (!current_hazard_lights_cmd_ptr_) {
    return;
  }
  HazardLightsReport msg;
  msg.stamp = get_clock()->now();
  msg.report = current_hazard_lights_cmd_ptr_->command;
  pub_hazard_lights_report_->publish(msg);
}

void SimplePlanningSimulator::publish_tf(const Odometry & odometry)
{
  TransformStamped tf;
  tf.header.stamp = get_clock()->now();
  tf.header.frame_id = origin_frame_id_;
  tf.child_frame_id = simulated_frame_id_;
  tf.transform.translation.x = odometry.pose.pose.position.x;
  tf.transform.translation.y = odometry.pose.pose.position.y;
  tf.transform.translation.z = odometry.pose.pose.position.z;
  tf.transform.rotation = odometry.pose.pose.orientation;

  tf2_msgs::msg::TFMessage tf_msg{};
  tf_msg.transforms.emplace_back(std::move(tf));
  pub_tf_->publish(tf_msg);
}

void SimplePlanningSimulator::publish_actuation_status()
{
  auto actuation_status = vehicle_model_ptr_->getActuationStatus();
  if (!actuation_status.has_value()) {
    return;
  }

  actuation_status.value().header.stamp = get_clock()->now();
  actuation_status.value().header.frame_id = simulated_frame_id_;
  pub_actuation_status_->publish(actuation_status.value());
}
}  // namespace autoware::simulator::simple_planning_simulator

RCLCPP_COMPONENTS_REGISTER_NODE(
  autoware::simulator::simple_planning_simulator::SimplePlanningSimulator)
