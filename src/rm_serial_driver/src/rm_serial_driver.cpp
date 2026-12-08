// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#include <tf2/LinearMath/Quaternion.h>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>
#include <serial_driver/serial_driver.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// C++ system
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rm_serial_driver/crc.hpp"
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/packet_stream.hpp"
#include "rm_serial_driver/rm_serial_driver.hpp"
#include "rm_serial_driver/trajectory_packet.hpp"

namespace rm_serial_driver
{
RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions & options)
: Node("rm_serial_driver", options),
  owned_ctx_{new IoContext(2)},
  serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)}
{
  RCLCPP_INFO(get_logger(), "Start RMSerialDriver!");

  getParams();

  // These values build the planner once. Reject misleading live changes that used
  // to update the parameter service without changing the running solver.
  rcl_interfaces::msg::ParameterDescriptor startup_only;
  startup_only.read_only = true;
  startup_only.description = "Startup-only; change YAML/launch arguments and restart serial_driver";
  mpc_frame_enabled_ = declare_parameter("diagnostics.mpc_frame", false, startup_only);
  diagnostic_run_id_ = std::to_string(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                        std::chrono::steady_clock::now().time_since_epoch())
                                        .count());
  reference_mode_ = parse_reference_mode(
    declare_parameter<std::string>("aim.reference_mode", "ballistic", startup_only));
  los_hold_tracked_armor_ = declare_parameter("aim.los_hold_tracked_armor", false, startup_only);
  if (los_hold_tracked_armor_ && reference_mode_ != AimReferenceMode::LineOfSight) {
    throw std::invalid_argument("aim.los_hold_tracked_armor requires line_of_sight mode");
  }
  RCLCPP_INFO(
    get_logger(), "LOS tracked-armor hold: %s (bench reference; no orbit forecast)",
    los_hold_tracked_armor_ ? "ON" : "OFF");

  mpc_horizon_ = static_cast<std::size_t>(declare_parameter<int>("mpc.horizon", 100, startup_only));
  planning_period_ms_ = declare_parameter("mpc.planning_period_ms", 10.0, startup_only);
  mpc_dt_ = declare_parameter("mpc.dt", 0.01, startup_only);
  bullet_speed_ = declare_parameter("aim.bullet_speed", 25.0, startup_only);
  system_delay_ = declare_parameter("aim.system_delay", 0.03, startup_only);
  gravity_ = declare_parameter("aim.gravity", 9.80665, startup_only);
  const auto & overrides = get_node_parameters_interface()->get_parameter_overrides();
  if (overrides.count("mpc.pitch_min") || overrides.count("mpc.pitch_max")) {
    throw std::invalid_argument(
      "Remove legacy mechanical mpc.pitch_min/max; use trajectory.world_pitch_min/max in world "
      "radians");
  }
  const auto pitch_frame = declare_parameter<std::string>("trajectory.pitch_frame", "world");
  trajectory_policy_.ttl_ms = declare_parameter<int>("trajectory.ttl_ms", 40);
  trajectory_policy_.transport_age_ms = declare_parameter<int>("trajectory.transport_age_ms", 2);
  trajectory_policy_.pitch_min =
    declare_parameter("trajectory.world_pitch_min", -std::acos(-1.0) / 2.0);
  trajectory_policy_.pitch_max =
    declare_parameter("trajectory.world_pitch_max", std::acos(-1.0) / 2.0);
  trajectory_policy_.target_timeout_ms =
    declare_parameter("aim.target_timeout_ms", 50.0, startup_only);
  detection_timeout_ms_ =
    declare_parameter("aim.detection_freshness_timeout_ms", 60.0, startup_only);
  detection_max_image_radius_px_ =
    declare_parameter("aim.detection_max_image_radius_px", 240.0, startup_only);
  detection_required_frames_ = static_cast<std::size_t>(
    declare_parameter<int>("aim.reacquire_required_frames", 3, startup_only));
  target_yaw_reversal_window_ms_ =
    declare_parameter("aim.target_yaw_reversal_window_ms", 500.0, startup_only);
  target_yaw_unstable_hold_ms_ =
    declare_parameter("aim.target_yaw_unstable_hold_ms", 300.0, startup_only);
  target_yaw_max_reversals_ = static_cast<std::size_t>(
    declare_parameter<int>("aim.target_yaw_max_reversals", 2, startup_only));
  MpcLimits limits;
  limits.yaw_speed = declare_parameter("mpc.yaw_speed_limit", 5.0, startup_only);
  limits.pitch_speed = declare_parameter("mpc.pitch_speed_limit", 0.6, startup_only);
  limits.yaw_acc = declare_parameter("mpc.yaw_acc_limit", 20.0, startup_only);
  limits.pitch_acc = declare_parameter("mpc.pitch_acc_limit", 8.0, startup_only);
  MpcWeights weights;
  weights.angle = declare_parameter("mpc.angle_weight", 30.0, startup_only);
  weights.speed = declare_parameter("mpc.speed_weight", 0.8, startup_only);
  weights.acceleration = declare_parameter("mpc.acceleration_weight", 0.04, startup_only);
  weights.acceleration_delta = declare_parameter("mpc.jerk_weight", 0.2, startup_only);
  trajectory_policy_.limits = limits;
  diagnostic_weights_ = weights;
  validate_world_policy(trajectory_policy_, pitch_frame);
  if (
    !std::isfinite(bullet_speed_) || bullet_speed_ <= 1.0 || !std::isfinite(system_delay_) ||
    system_delay_ < 0.0 || !std::isfinite(gravity_) || gravity_ <= 0.0 ||
    !std::isfinite(planning_period_ms_) || planning_period_ms_ <= 0.0 ||
    planning_period_ms_ > 100.0 || !std::isfinite(detection_timeout_ms_) ||
    detection_timeout_ms_ <= 0.0 || detection_timeout_ms_ > 200.0 ||
    !std::isfinite(detection_max_image_radius_px_) || detection_max_image_radius_px_ <= 0.0 ||
    detection_required_frames_ == 0 || detection_required_frames_ > 20 ||
    !std::isfinite(target_yaw_reversal_window_ms_) || target_yaw_reversal_window_ms_ <= 0.0 ||
    target_yaw_reversal_window_ms_ > 2000.0 ||
    !std::isfinite(target_yaw_unstable_hold_ms_) || target_yaw_unstable_hold_ms_ < 0.0 ||
    target_yaw_unstable_hold_ms_ > 2000.0 || target_yaw_max_reversals_ < 1 ||
    target_yaw_max_reversals_ > 20) {
    throw std::invalid_argument("invalid ballistic, planning, or A6 freshness parameters");
  }
  DetectionFreshnessConfig detection_config;
  detection_config.timeout_ns =
    static_cast<std::uint64_t>(detection_timeout_ms_ * 1'000'000.0);
  detection_config.required_consecutive_frames = detection_required_frames_;
  detection_gate_ = std::make_unique<DetectionFreshnessGate>(detection_config);
  TargetYawRateGuardConfig yaw_guard_config;
  yaw_guard_config.reversal_window_ns =
    static_cast<std::uint64_t>(target_yaw_reversal_window_ms_ * 1'000'000.0);
  yaw_guard_config.unstable_hold_ns =
    static_cast<std::uint64_t>(target_yaw_unstable_hold_ms_ * 1'000'000.0);
  yaw_guard_config.max_reversals = target_yaw_max_reversals_;
  target_yaw_guard_ = std::make_unique<TargetYawRateGuard>(yaw_guard_config);
  mpc_ = std::make_unique<MpcPlanner>(
    mpc_horizon_, mpc_dt_, limits, weights, trajectory_policy_.ttl_ms * 0.001);
  feedback_state_ = FeedbackStateEstimator(limits);
  RCLCPP_INFO(
    get_logger(), "Planning mode: Tongji target-trajectory at %.1f Hz",
    1000.0 / planning_period_ms_);
  RCLCPP_INFO(
    get_logger(), "Aim reference mode: %s (MPC settings apply at startup)",
    reference_mode_ == AimReferenceMode::LineOfSight ? "line_of_sight" : "ballistic");
  RCLCPP_INFO(
    get_logger(),
    "Detection gate: timeout %.1f ms, radius %.1f px, reacquire %zu frames",
    detection_timeout_ms_, detection_max_image_radius_px_, detection_required_frames_);
  RCLCPP_INFO(
    get_logger(),
    "Target yaw guard: %zu reversals / %.1f ms, hold %.1f ms",
    target_yaw_max_reversals_, target_yaw_reversal_window_ms_,
    target_yaw_unstable_hold_ms_);

  // TF broadcaster
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Create Publisher
  latency_pub_ = this->create_publisher<std_msgs::msg::Float64>("/latency", 10);
  trajectory_pub_ =
    this->create_publisher<std_msgs::msg::Float64MultiArray>("/serial_driver/trajectory", 10);
  reference_pub_ =
    this->create_publisher<std_msgs::msg::Float64MultiArray>("/serial_driver/reference_debug", 10);
  gimbal_rate_debug_pub_ =
    this->create_publisher<std_msgs::msg::Float64MultiArray>("/serial_driver/gimbal_rate", 10);
  planner_status_pub_ =
    this->create_publisher<std_msgs::msg::String>("/serial_driver/planner_status", 10);
  if (mpc_frame_enabled_) {
    mpc_frame_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/serial_driver/mpc_frame", rclcpp::SensorDataQoS());
  }
  marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/aiming_point", 10);

  // Detect parameter client
  detector_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "armor_detector");

  // Tracker reset service client
  reset_tracker_client_ = this->create_client<std_srvs::srv::Trigger>("/tracker/reset");

  try {
    serial_driver_->init_port(device_name_, *device_config_);
    if (!serial_driver_->port()->is_open()) {
      serial_driver_->port()->open();
      receive_thread_ = std::thread(&RMSerialDriver::receiveData, this);
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      get_logger(), "Error creating serial port: %s - %s", device_name_.c_str(), ex.what());
    throw ex;
  }

  aiming_point_.header.frame_id = "odom";
  aiming_point_.ns = "aiming_point";
  aiming_point_.type = visualization_msgs::msg::Marker::SPHERE;
  aiming_point_.action = visualization_msgs::msg::Marker::ADD;
  aiming_point_.scale.x = aiming_point_.scale.y = aiming_point_.scale.z = 0.12;
  aiming_point_.color.r = 1.0;
  aiming_point_.color.g = 1.0;
  aiming_point_.color.b = 1.0;
  aiming_point_.color.a = 1.0;
  aiming_point_.lifetime = rclcpp::Duration::from_seconds(0.1);

  // Create Subscription
  target_sub_ = this->create_subscription<auto_aim_interfaces::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&RMSerialDriver::receiveTarget, this, std::placeholders::_1));
  detection_sub_ = this->create_subscription<auto_aim_interfaces::msg::Armors>(
    "/detector/armors", rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&RMSerialDriver::receiveDetections, this, std::placeholders::_1));
  planning_timer_ = this->create_wall_timer(
    std::chrono::duration<double, std::milli>(planning_period_ms_),
    std::bind(&RMSerialDriver::planningLoop, this));
}

RMSerialDriver::~RMSerialDriver()
{
  shutting_down_.store(true, std::memory_order_release);
  {
    std::lock_guard<std::mutex> reconnect_lock(reopen_mutex_);
    // Closing the port releases receive() so the worker can observe shutdown.
    if (serial_driver_->port()->is_open()) {
      serial_driver_->port()->close();
    }
  }

  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  if (owned_ctx_) {
    owned_ctx_->waitForExit();
  }
}

void RMSerialDriver::receiveData()
{
  std::vector<uint8_t> data(64);
  ReceivePacketParser parser;
  ExtendedReceivePacketParser extended_parser;

  while (rclcpp::ok()) {
    const auto observed_revision = port_revision_.load(std::memory_order_acquire);
    try {
      // read_some may return a fragment, one packet, or several packets.
      const auto received = serial_driver_->port()->receive(data);
      for (std::size_t i = 0; i < received; ++i) {
        ExtendedReceivePacket extended{};
        if (extended_parser.push(data[i], extended)) {
          const double yaw_rate = from_fixed16(extended.yaw_rate);
          const double pitch_rate = from_fixed16(extended.pitch_rate);
          const double roll_rate = from_fixed16(extended.roll_rate);
          std::lock_guard<std::mutex> lock(feedback_mutex_);
          const auto now_ns =
            static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                         std::chrono::steady_clock::now().time_since_epoch())
                                         .count());
          feedback_observation_.roll = from_fixed16(extended.roll);
          feedback_observation_.pitch = from_fixed16(extended.pitch);
          feedback_observation_.yaw = from_fixed16(extended.yaw);
          feedback_observation_.roll_rate = roll_rate;
          feedback_observation_.pitch_rate = pitch_rate;
          feedback_observation_.yaw_rate = yaw_rate;
          feedback_observation_.mcu_time_ms = extended.mcu_time_ms;
          feedback_observation_.extended_sequence = extended.sequence;
          feedback_observation_.rates_available = true;
          feedback_state_.add_measured(
            now_ns, feedback_observation_.yaw, feedback_observation_.pitch,
            feedback_observation_.yaw_rate, feedback_observation_.pitch_rate);
          std_msgs::msg::Float64MultiArray rates;
          rates.data = {
            yaw_rate, pitch_rate, roll_rate,
            static_cast<double>(extended.sequence),
            static_cast<double>(extended.mcu_time_ms)};
          gimbal_rate_debug_pub_->publish(rates);
        }
        ReceivePacket packet{};
        if (parser.push(data[i], packet)) {
          {
            std::lock_guard<std::mutex> lock(feedback_mutex_);
            feedback_observation_.available = true;
            feedback_observation_.received_steady_ns =
              std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count();
            ++feedback_observation_.counter;
            feedback_observation_.roll = from_fixed16(packet.roll);
            feedback_observation_.pitch = from_fixed16(packet.pitch);
            feedback_observation_.yaw = from_fixed16(packet.yaw);
            feedback_state_.add(
              feedback_observation_.received_steady_ns, feedback_observation_.yaw,
              feedback_observation_.pitch);
          }
          if (!initial_set_param_ || packet.detect_color != previous_receive_color_) {
            setParam(rclcpp::Parameter("detect_color", packet.detect_color));
            previous_receive_color_ = packet.detect_color;
          }

          if (packet.reset_tracker) {
            resetTracker();
          }

          geometry_msgs::msg::TransformStamped t;
          timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
          t.header.stamp = this->now() + rclcpp::Duration::from_seconds(timestamp_offset_);
          t.header.frame_id = "odom";
          t.child_frame_id = "gimbal_link";
          tf2::Quaternion q;
          q.setRPY(from_fixed16(packet.roll), from_fixed16(packet.pitch), from_fixed16(packet.yaw));
          t.transform.rotation = tf2::toMsg(q);
          tf_broadcaster_->sendTransform(t);

          if (std::abs(from_fixed16(packet.aim_x)) > 0.01) {
            aiming_point_.header.stamp = this->now();
            aiming_point_.pose.position.x = from_fixed16(packet.aim_x);
            aiming_point_.pose.position.y = from_fixed16(packet.aim_y);
            aiming_point_.pose.position.z = from_fixed16(packet.aim_z);
            marker_pub_->publish(aiming_point_);
          }
        }
      }
      RCLCPP_DEBUG_THROTTLE(
        get_logger(), *get_clock(), 1000, "Feedback 5A=%u/%u, extended 5B=%u/%u", parser.frames(),
        parser.crc_errors(), extended_parser.frames(), extended_parser.crc_errors());
    } catch (const std::exception & ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 20, "Error while receiving data: %s", ex.what());
      parser.reset();
      extended_parser.reset();
      reopenPort(observed_revision);
    }
  }
}

void RMSerialDriver::receiveTarget(auto_aim_interfaces::msg::Target::SharedPtr msg)
{
  if (msg->tracking) {
    const auto now_ns = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch())
        .count());
    const auto guarded = target_yaw_guard_->update(
      msg->id, msg->armors_num, msg->yaw, msg->v_yaw, now_ns);
    msg->yaw = guarded.yaw;
    msg->v_yaw = guarded.v_yaw;
  } else {
    target_yaw_guard_->reset();
  }
  bool reset_detection_gate = false;
  {
    std::lock_guard<std::mutex> lock(target_mutex_);
    const bool was_tracking = latest_target_ && latest_target_->tracking;
    const std::string previous_id = latest_target_ ? latest_target_->id : std::string{};
    const int previous_armors = latest_target_ ? latest_target_->armors_num : 0;
    reset_detection_gate =
      msg->tracking && (!was_tracking || previous_id != msg->id);
    if (
      !msg->tracking || previous_id != msg->id || previous_armors != msg->armors_num)
    {
      locked_armor_ = -1;
    }
    latest_target_ = std::move(msg);
  }
  if (reset_detection_gate) {
    std::lock_guard<std::mutex> lock(detection_mutex_);
    detection_gate_->reset();
  }
}

void RMSerialDriver::receiveDetections(auto_aim_interfaces::msg::Armors::SharedPtr msg)
{
  bool matching_detection = false;
  {
    std::lock_guard<std::mutex> lock(target_mutex_);
    if (latest_target_ && latest_target_->tracking && !latest_target_->id.empty()) {
      for (const auto & armor : msg->armors) {
        if (
          armor.number == latest_target_->id &&
          detectionWithinImageRadius(
            armor.distance_to_image_center, detection_max_image_radius_px_))
        {
          matching_detection = true;
          break;
        }
      }
    }
  }
  const auto now_ns = static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch())
      .count());
  std::lock_guard<std::mutex> lock(detection_mutex_);
  detection_gate_->observe(matching_detection, now_ns);
}

void RMSerialDriver::planningLoop()
{
  auto_aim_interfaces::msg::Target::SharedPtr target;
  {
    std::lock_guard<std::mutex> lock(target_mutex_);
    target = latest_target_;
  }
  if (target) {
    sendData(target);
  }
}

void RMSerialDriver::sendData(const auto_aim_interfaces::msg::Target::SharedPtr msg)
{
  const auto observed_revision = port_revision_.load(std::memory_order_acquire);
  try {
    auto reference_origin = std::chrono::steady_clock::now();
    MpcFrameDiagnostics frame;
    frame.reference_progression = false;
    if (reference_port_revision_ != observed_revision) {
      mpc_->reset();
      reference_port_revision_ = observed_revision;
    }
    frame.target = {msg->position.x, msg->position.y, msg->position.z, msg->velocity.x,
                    msg->velocity.y, msg->velocity.z, msg->yaw,        msg->v_yaw,
                    msg->radius_1,   msg->radius_2,   msg->dz,         msg->armors_num};
    frame.config = {mpc_horizon_, mpc_dt_, system_delay_, bullet_speed_, gravity_, reference_mode_};
    frame.config.feedback_origin = los_hold_tracked_armor_;
    frame.config.los_hold_tracked_armor = los_hold_tracked_armor_;
    frame.config.locked_armor = locked_armor_;
    {
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      reference_origin = std::chrono::steady_clock::now();
      const auto ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(reference_origin.time_since_epoch())
          .count();
      frame.feedback = feedback_observation_;
      try {
        frame.initial = feedback_state_.at(static_cast<std::uint64_t>(ns));
        frame.raw_initial = feedback_state_.raw_fit();
        frame.initial_model_limited = feedback_state_.model_limited();
        frame.initial_ready = true;
      } catch (const std::domain_error & ex) {
        frame.initial_error = ex.what();
      }
    }
    const auto origin_ns = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(reference_origin.time_since_epoch())
        .count());
    if (
      last_plan_origin_ns_ &&
      origin_ns - last_plan_origin_ns_ >
        static_cast<std::uint64_t>(trajectory_policy_.ttl_ms) * 1000000ULL) {
      mpc_->reset();
    }
    last_plan_origin_ns_ = origin_ns;
    frame.previous_control = mpc_->control_history();
    if (mpc_frame_enabled_) {
      frame.frame_id = ++diagnostic_frame_id_;
      frame.run_id = diagnostic_run_id_;
      frame.origin_steady_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(reference_origin.time_since_epoch())
          .count();
      frame.target_id = msg->id;
      frame.tracking = msg->tracking;
      frame.target_stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
      frame.policy = trajectory_policy_;
      frame.weights = diagnostic_weights_;
    }
    TrajectoryCommand command;
    std::string planner_status = "no_tracking_target";
    double reference_yaw = std::numeric_limits<double>::quiet_NaN();
    double reference_pitch = std::numeric_limits<double>::quiet_NaN();
    command.sequence = ++trajectory_sequence_;
    command.host_ms = static_cast<uint32_t>(this->now().nanoseconds() / 1000000LL);
    command.ttl_ms = static_cast<uint16_t>(trajectory_policy_.ttl_ms);
    const double message_age = (this->now() - msg->header.stamp).seconds();
    try {
      if (msg->tracking && (msg->armors_num == 2 || msg->armors_num == 3 || msg->armors_num == 4)) {
        const auto detection_now_ns = static_cast<std::uint64_t>(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
        bool detection_ready = false;
        std::size_t detection_frames = 0;
        std::uint64_t detection_age_ns = 0;
        {
          std::lock_guard<std::mutex> lock(detection_mutex_);
          detection_ready = detection_gate_->ready(detection_now_ns);
          detection_frames = detection_gate_->consecutive_frames();
          detection_age_ns = detection_gate_->age_ns(detection_now_ns);
        }
        if (!detection_ready) {
          if (detection_frames < detection_required_frames_) {
            throw std::domain_error("detection_reacquiring");
          }
          if (
            detection_age_ns >
            static_cast<std::uint64_t>(detection_timeout_ms_ * 1'000'000.0))
          {
            throw std::domain_error("detection_stale");
          }
          throw std::domain_error("detection_reacquiring");
        }
        const auto age_error = target_age_error(message_age, trajectory_policy_);
        if (!age_error.empty()) {
          throw std::domain_error(age_error);
        }
        ReferenceTrace trace;
        auto reference = build_reference_window(
          frame.target, message_age, frame.config, &trace);
        if (!trace.armor_indices.empty()) {
          locked_armor_ = trace.armor_indices.front();
        }
        if (mpc_frame_enabled_) {
          frame.reference = reference;
          frame.trace = std::move(trace);
        }
        const std::size_t center = mpc_horizon_ / 2;
        reference_yaw = reference.at(center).yaw;
        reference_pitch = reference.at(center).pitch;
        frame.reference_initial = {reference.front().yaw, reference.front().pitch, 0.0, 0.0};
        frame.reference_initial_ready = true;
        frame.reference_carried = false;
        const PlannedState plan = mpc_->solve(reference);
        if (mpc_frame_enabled_) {
          frame.plan = plan;
          frame.plan_ready = true;
        }
        command.valid = true;
        command.yaw = static_cast<float>(plan.yaw);
        command.pitch = static_cast<float>(plan.pitch);
        command.yaw_speed = static_cast<float>(plan.yaw_speed);
        command.pitch_speed = static_cast<float>(plan.pitch_speed);
        command.yaw_acc = static_cast<float>(plan.yaw_acc);
        command.pitch_acc = static_cast<float>(plan.pitch_acc);
        planner_status = reference_mode_ == AimReferenceMode::LineOfSight
                           ? "ok_tongji_line_of_sight_trajectory"
                           : "ok_tongji_target_trajectory";
      } else {
        mpc_->reset();
        if (msg->tracking) {
          planner_status = "invalid_armor_count";
        }
      }
    } catch (const std::logic_error & ex) {
      // Always send a newer valid=0 to revoke the MCU's previous reference.
      revoke_trajectory(command);
      mpc_->reset();
      planner_status = ex.what();
    }
    const double elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - reference_origin)
        .count();
    const auto contract_error = finalize_world_trajectory(command, trajectory_policy_, elapsed_ms);
    if (!contract_error.empty()) {
      planner_status = contract_error;
      mpc_->reset();
    }
    const auto packed = pack_trajectory(command);
    const std::vector<uint8_t> data(packed.begin(), packed.end());

    sendPacketFully(data, [this](const std::vector<uint8_t> & remaining) {
      return serial_driver_->port()->send(remaining);
    });

    std_msgs::msg::Float64MultiArray trajectory_debug;
    trajectory_debug.data = {
      command.valid ? 1.0 : 0.0,
      static_cast<double>(command.sequence),
      static_cast<double>(command.host_ms),
      static_cast<double>(command.age_ms),
      static_cast<double>(command.ttl_ms),
      static_cast<double>(command.yaw),
      static_cast<double>(command.pitch),
      static_cast<double>(command.yaw_speed),
      static_cast<double>(command.pitch_speed),
      static_cast<double>(command.yaw_acc),
      static_cast<double>(command.pitch_acc),
    };
    trajectory_pub_->publish(trajectory_debug);
    std_msgs::msg::Float64MultiArray reference_debug;
    reference_debug.data = {
      reference_yaw, reference_pitch, elapsed_ms,
      reference_mode_ == AimReferenceMode::LineOfSight ? 1.0 : 0.0};
    reference_pub_->publish(reference_debug);
    std_msgs::msg::String status_message;
    status_message.data = planner_status;
    planner_status_pub_->publish(status_message);

    std_msgs::msg::Float64 latency;
    latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
    RCLCPP_DEBUG_STREAM(get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
    latency_pub_->publish(latency);
    if (mpc_frame_enabled_) {
      // Observation only, after USB write completion. Diagnostic errors cannot
      // change a command, reset the planner, or trigger USB reconnection.
      try {
        frame.message_age = message_age;
        frame.elapsed_ms = elapsed_ms;
        frame.wire = command;
        frame.wire_bytes = data;
        frame.reason = planner_status;
        std_msgs::msg::String diagnostic;
        diagnostic.data = frame_json(frame);
        mpc_frame_pub_->publish(diagnostic);
      } catch (const std::exception & ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000, "MPC diagnostic publish failed: %s", ex.what());
      }
    }
  } catch (const std::logic_error & ex) {
    mpc_->reset();
    // Errors outside planning/contract validation still leave MCU expiry active.
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 1000, "Rejected target packet: %s", ex.what());
  } catch (const std::exception & ex) {
    mpc_->reset();
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort(observed_revision);
  }
}

void RMSerialDriver::getParams()
{
  using FlowControl = drivers::serial_driver::FlowControl;
  using Parity = drivers::serial_driver::Parity;
  using StopBits = drivers::serial_driver::StopBits;

  uint32_t baud_rate{};
  auto fc = FlowControl::NONE;
  auto pt = Parity::NONE;
  auto sb = StopBits::ONE;

  try {
    device_name_ = declare_parameter<std::string>("device_name", "");
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The device name provided was invalid");
    throw ex;
  }

  try {
    baud_rate = declare_parameter<int>("baud_rate", 0);
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The baud_rate provided was invalid");
    throw ex;
  }

  try {
    const auto fc_string = declare_parameter<std::string>("flow_control", "");

    if (fc_string == "none") {
      fc = FlowControl::NONE;
    } else if (fc_string == "hardware") {
      fc = FlowControl::HARDWARE;
    } else if (fc_string == "software") {
      fc = FlowControl::SOFTWARE;
    } else {
      throw std::invalid_argument{
        "The flow_control parameter must be one of: none, software, or hardware."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The flow_control provided was invalid");
    throw ex;
  }

  try {
    const auto pt_string = declare_parameter<std::string>("parity", "");

    if (pt_string == "none") {
      pt = Parity::NONE;
    } else if (pt_string == "odd") {
      pt = Parity::ODD;
    } else if (pt_string == "even") {
      pt = Parity::EVEN;
    } else {
      throw std::invalid_argument{"The parity parameter must be one of: none, odd, or even."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The parity provided was invalid");
    throw ex;
  }

  try {
    const auto sb_string = declare_parameter<std::string>("stop_bits", "");

    if (sb_string == "1" || sb_string == "1.0") {
      sb = StopBits::ONE;
    } else if (sb_string == "1.5") {
      sb = StopBits::ONE_POINT_FIVE;
    } else if (sb_string == "2" || sb_string == "2.0") {
      sb = StopBits::TWO;
    } else {
      throw std::invalid_argument{"The stop_bits parameter must be one of: 1, 1.5, or 2."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
    throw ex;
  }

  device_config_ =
    std::make_unique<drivers::serial_driver::SerialPortConfig>(baud_rate, fc, pt, sb);
}

void RMSerialDriver::reopenPort(std::uint64_t observed_revision)
{
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    feedback_state_.clear();
    feedback_observation_.available = false;
  }
  std::unique_lock<std::mutex> reconnect_lock(reopen_mutex_);
  if (
    shutting_down_.load(std::memory_order_acquire) ||
    port_revision_.load(std::memory_order_acquire) != observed_revision) {
    return;
  }

  while (rclcpp::ok() && !shutting_down_.load(std::memory_order_acquire)) {
    RCLCPP_WARN(get_logger(), "Attempting to reopen port");
    try {
      if (serial_driver_->port()->is_open()) {
        serial_driver_->port()->close();
      }
      serial_driver_->port()->open();
      port_revision_.fetch_add(1, std::memory_order_release);
      RCLCPP_INFO(get_logger(), "Successfully reopened port");
      return;
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(get_logger(), "Error while reopening port: %s", ex.what());
    }
    rclcpp::sleep_for(std::chrono::seconds(1));
  }
}

void RMSerialDriver::setParam(const rclcpp::Parameter & param)
{
  if (!detector_param_client_->service_is_ready()) {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }

  if (
    !set_param_future_.valid() ||
    set_param_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    RCLCPP_INFO(get_logger(), "Setting detect_color to %ld...", param.as_int());
    set_param_future_ = detector_param_client_->set_parameters(
      {param}, [this, param](const ResultFuturePtr & results) {
        for (const auto & result : results.get()) {
          if (!result.successful) {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(get_logger(), "Successfully set detect_color to %ld!", param.as_int());
        initial_set_param_ = true;
      });
  }
}

void RMSerialDriver::resetTracker()
{
  if (!reset_tracker_client_->service_is_ready()) {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping tracker reset");
    return;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  reset_tracker_client_->async_send_request(request);
  RCLCPP_INFO(get_logger(), "Reset tracker!");
}

}  // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
