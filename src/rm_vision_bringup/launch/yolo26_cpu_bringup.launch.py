import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory


sys.path.append(
    os.path.join(get_package_share_directory("rm_vision_bringup"), "launch"))


def generate_launch_description():
    from common import launch_params, node_params, robot_state_publisher, tracker_node
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, Shutdown, TimerAction
    from launch.substitutions import LaunchConfiguration
    from launch_ros.parameter_descriptions import ParameterValue
    from launch_ros.descriptions import ComposableNode
    from launch_ros.actions import ComposableNodeContainer, Node

    if launch_params["camera"] != "hik":
        raise RuntimeError("YOLO26 DNN launch currently requires the hik camera")

    with open(node_params, "r", encoding="utf-8") as stream:
        parameters = yaml.safe_load(stream)
    camera_parameters = parameters["/camera_node"]["ros__parameters"]
    detector_parameters = parameters["/armor_detector"]["ros__parameters"]

    camera_detector_container = ComposableNodeContainer(
        name="camera_detector_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[
            ComposableNode(
                package="hik_camera",
                plugin="hik_camera::HikCameraNode",
                name="camera_node",
                parameters=[camera_parameters],
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
            ComposableNode(
                package="yolo26_dnn_detector",
                plugin="rm_auto_aim::Yolo26DnnNode",
                name="armor_detector",
                parameters=[detector_parameters],
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
        ],
        output="both",
        emulate_tty=True,
        on_exit=Shutdown(),
    )
    serial_config = parameters["/serial_driver"]["ros__parameters"]
    tuning_arguments = [
        ("mpc_frame_diagnostics", "diagnostics.mpc_frame", False, bool),
        ("mpc_planning_period_ms", "mpc.planning_period_ms", 10.0, float),
        ("aim_reference_mode", "aim.reference_mode", "ballistic", str),
        ("los_hold_tracked_armor", "aim.los_hold_tracked_armor", False, bool),
        ("detection_freshness_timeout_ms", "aim.detection_freshness_timeout_ms", 60.0, float),
        ("detection_max_image_radius_px", "aim.detection_max_image_radius_px", 240.0, float),
        ("reacquire_required_frames", "aim.reacquire_required_frames", 3, int),
        ("target_yaw_reversal_window_ms", "aim.target_yaw_reversal_window_ms", 500.0, float),
        ("target_yaw_unstable_hold_ms", "aim.target_yaw_unstable_hold_ms", 300.0, float),
        ("target_yaw_max_reversals", "aim.target_yaw_max_reversals", 2, int),
        ("mpc_angle_weight", "mpc.angle_weight", 30.0, float),
        ("mpc_speed_weight", "mpc.speed_weight", 0.8, float),
        ("mpc_acceleration_weight", "mpc.acceleration_weight", 0.04, float),
        ("mpc_jerk_weight", "mpc.jerk_weight", 0.2, float),
    ]
    launch_arguments = [DeclareLaunchArgument(name, default_value=str(serial_config.get(key, default)))
                        for name, key, default, _ in tuning_arguments]
    serial_overrides = {key: ParameterValue(LaunchConfiguration(name), value_type=kind)
                        for name, key, _, kind in tuning_arguments}
    serial_driver_node = Node(
        package="rm_serial_driver",
        executable="rm_serial_driver_node",
        name="serial_driver",
        parameters=[node_params, serial_overrides],
        output="both",
        emulate_tty=True,
        on_exit=Shutdown(),
    )

    delay_serial = TimerAction(period=1.5, actions=[serial_driver_node])
    delay_tracker = TimerAction(period=2.0, actions=[tracker_node])
    return LaunchDescription(
        launch_arguments +
        [robot_state_publisher, camera_detector_container, delay_serial, delay_tracker])
