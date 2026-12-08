// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
#define RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_

#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <serial_driver/serial_driver.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>

// C++ system
#include <atomic>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "rm_serial_driver/aim_reference.hpp"
#include "rm_serial_driver/detection_freshness_gate.hpp"
#include "rm_serial_driver/feedback_state.hpp"
#include "rm_serial_driver/mpc_frame_diagnostics.hpp"
#include "rm_serial_driver/mpc_planner.hpp"
#include "rm_serial_driver/reference_state.hpp"
#include "rm_serial_driver/target_yaw_rate_guard.hpp"
#include "rm_serial_driver/world_trajectory_contract.hpp"

namespace rm_serial_driver
{
class RMSerialDriver : public rclcpp::Node
{
public:
  explicit RMSerialDriver(const rclcpp::NodeOptions & options);

  ~RMSerialDriver() override;

private:
  void getParams();

  void receiveData();

  void receiveTarget(auto_aim_interfaces::msg::Target::SharedPtr msg);

  void receiveDetections(auto_aim_interfaces::msg::Armors::SharedPtr msg);

  void planningLoop();

  void sendData(auto_aim_interfaces::msg::Target::SharedPtr msg);

  void reopenPort(std::uint64_t observed_revision);

  void setParam(const rclcpp::Parameter & param);

  void resetTracker();

  // Serial port
  std::unique_ptr<IoContext> owned_ctx_;
  std::string device_name_;
  std::unique_ptr<drivers::serial_driver::SerialPortConfig> device_config_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;

  // Param client to set detect_colr
  using ResultFuturePtr = std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>>;
  bool initial_set_param_ = false;
  uint8_t previous_receive_color_ = 0;
  rclcpp::AsyncParametersClient::SharedPtr detector_param_client_;
  ResultFuturePtr set_param_future_;

  // Service client to reset tracker
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_tracker_client_;

  // Aimimg point receiving from serial port for visualization
  visualization_msgs::msg::Marker aiming_point_;

  // Broadcast tf from odom to gimbal_link
  double timestamp_offset_ = 0;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr target_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Armors>::SharedPtr detection_sub_;
  rclcpp::TimerBase::SharedPtr planning_timer_;
  std::mutex target_mutex_;
  auto_aim_interfaces::msg::Target::SharedPtr latest_target_;
  int locked_armor_ = -1;
  std::mutex detection_mutex_;
  std::unique_ptr<DetectionFreshnessGate> detection_gate_;
  std::unique_ptr<TargetYawRateGuard> target_yaw_guard_;
  double detection_timeout_ms_ = 60.0;
  double detection_max_image_radius_px_ = 240.0;
  std::size_t detection_required_frames_ = 3;
  double target_yaw_reversal_window_ms_ = 500.0;
  double target_yaw_unstable_hold_ms_ = 300.0;
  std::size_t target_yaw_max_reversals_ = 2;

  // For debug usage
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr latency_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr reference_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gimbal_rate_debug_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr planner_status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mpc_frame_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;

  std::thread receive_thread_;
  std::mutex reopen_mutex_;
  std::atomic_bool shutting_down_{false};
  std::atomic<std::uint64_t> port_revision_{0};
  std::mutex feedback_mutex_;
  FeedbackObservation feedback_observation_;
  FeedbackStateEstimator feedback_state_;
  bool los_hold_tracked_armor_ = false;
  std::uint64_t reference_port_revision_ = 0;
  bool mpc_frame_enabled_ = false;
  std::string diagnostic_run_id_;
  std::uint64_t diagnostic_frame_id_ = 0;
  std::uint64_t last_plan_origin_ns_ = 0;
  MpcWeights diagnostic_weights_;
  std::unique_ptr<MpcPlanner> mpc_;
  AimReferenceMode reference_mode_ = AimReferenceMode::Ballistic;
  uint16_t trajectory_sequence_ = 0;
  std::size_t mpc_horizon_ = 100;
  double planning_period_ms_ = 10.0;
  double mpc_dt_ = 0.01, bullet_speed_ = 25.0, system_delay_ = 0.03, gravity_ = 9.80665;
  WorldTrajectoryPolicy trajectory_policy_;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
