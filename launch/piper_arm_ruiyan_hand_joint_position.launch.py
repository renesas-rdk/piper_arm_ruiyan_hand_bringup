# ********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
#
# Unless otherwise expressly agreed in writing between Renesas and you: 1) you may not use, copy, modify, distribute,
# display, or perform the contents; 2) you may not use any name or mark of Renesas for advertising or publicity
# purposes or in connection with your use of the contents; 3) RENESAS MAKES NO WARRANTY OR REPRESENTATIONS ABOUT THE
# SUITABILITY OF THE CONTENTS FOR ANY PURPOSE; THE CONTENTS ARE PROVIDED "AS IS" WITHOUT ANY EXPRESS OR IMPLIED
# WARRANTY, INCLUDING THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
# NON-INFRINGEMENT; AND 4) RENESAS SHALL NOT BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, OR CONSEQUENTIAL DAMAGES,
# INCLUDING DAMAGES RESULTING FROM LOSS OF USE, DATA, OR PROJECTS, WHETHER IN AN ACTION OF CONTRACT OR TORT, ARISING
# OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THE CONTENTS. Third-party contents included in this file may
# be subject to different terms.
# ********************************************************************************************************************

"""
Launch file for Agilex Piper Arm with Ruiyan RH2 Hand integrated system.

This launch file starts:
- ros2_control_node: Main controller manager for both arm and hand hardware interfaces
- robot_state_publisher: Publishes TF transforms from combined URDF
- joint_state_broadcaster: Publishes joint states from both arm and hand hardware
- hand_position_controller: Provides direct position commands for hand joints
- gpio_controller: Provides extended arm features (administrative control, pose feedback, status monitoring)
- foxglove_bridge: WebSocket bridge for Foxglove Studio visualization

Usage:
  # For physical robot with CAN and serial interfaces:
  ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_joint_position.launch.py
  ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_joint_position.launch.py arm_can_interface:=can1 hand_can_interface:=can2

  # For right hand configuration:
  ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_joint_position.launch.py hand_side:=right

  # For SIMULATION/TESTING without physical hardware (RECOMMENDED for testing):
  ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_joint_position.launch.py use_mock_hardware:=true

  Then connect Foxglove Studio to ws://<foxglove_bridge_ip>:8765


Test hand position commands:
  ros2 topic pub -1 /ruiyan_rh2_hand_joint_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0, 1.2, 1.4, 1.4, 1.4, 1.4]}"

  # Use standard gripper action interface:
  ros2 action send_goal /gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {position: [0.025], effort: [10.0]}}"

  # Or use simple topic interface:
  ros2 topic pub /gripper_command control_msgs/msg/GripperCommand "{position: 0.03, max_effort: 10.0}"

Test extended arm features with GPIO controller:
  # Monitor pose feedback during motion
  ros2 topic echo /agilex_piper_gpio_controller/gpio_states

Observe the integrated system moving in Foxglove Studio.

NOTE: Use 'use_mock_hardware:=true' for simulation or safe testing without physical hardware!
"""

import os
from typing import List

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def list_to_str(items: list, separator: str = " ") -> str:
    """Convert a list of items to a string with a specified separator."""
    string_items = [str(item) for item in items]
    return separator.join(string_items)


def launch_setup(context, *args, **kwargs) -> List:
    """Setup function to evaluate launch configurations at runtime."""
    # Get launch configurations
    use_mock_hardware_value = LaunchConfiguration("use_mock_hardware").perform(context)
    arm_can_interface_value = LaunchConfiguration("arm_can_interface").perform(context)
    arm_speed_value = LaunchConfiguration("arm_speed").perform(context)
    hand_can_interface_value = LaunchConfiguration("hand_can_interface").perform(
        context
    )
    hand_speed_value = LaunchConfiguration("hand_speed").perform(context)
    hand_side_value = LaunchConfiguration("hand_side").perform(context)
    gripper_mapping_value = LaunchConfiguration("gripper_mapping").perform(context)
    camera_mode_value = LaunchConfiguration("camera_mode").perform(context)

    # Initialize parameters dictionary
    camera_description_params = {}
    if camera_mode_value:
        camera_pose_calibration_file = os.path.join(
            get_package_share_directory("piper_arm_ruiyan_hand_bringup"),
            "config",
            "handeyecalibration",
            f"{camera_mode_value}.yaml",
        )

        if os.path.isfile(camera_pose_calibration_file):
            with open(camera_pose_calibration_file, "r") as f:
                calib_params = yaml.safe_load(f)
                camera_description_params.update(
                    {
                        "camera_xyz": list_to_str(
                            calib_params.get("position", []), separator=" "
                        ),
                        "camera_rpy": list_to_str(
                            calib_params.get("rpy", []), separator=" "
                        ),
                        "connect_link": calib_params.get("connect_link", ""),
                    }
                )

    # Get package directory
    pkg_share = get_package_share_directory("piper_arm_ruiyan_hand_bringup")

    # Select and process the appropriate XACRO file based on hand side
    if hand_side_value == "left":
        robot_description_xacro = os.path.join(
            pkg_share, "urdf", "piper_arm_ruiyan_hand_left.urdf.xacro"
        )
    else:
        robot_description_xacro = os.path.join(
            pkg_share, "urdf", "piper_arm_ruiyan_hand_right.urdf.xacro"
        )

    # Process XACRO file with parameters
    robot_description_raw = xacro.process_file(
        robot_description_xacro,
        mappings={
            "arm_can_interface": arm_can_interface_value,
            "hand_can_interface": hand_can_interface_value,
            "use_mock_hardware": use_mock_hardware_value,
            "motion_mode": "1",  # Joint mode for joint trajectory control
            "hand_speed": hand_speed_value,
            "arm_speed": arm_speed_value,
            **camera_description_params,
        },
    ).toxml()

    robot_description = {"robot_description": robot_description_raw}

    # Controller configuration files
    controller_config = os.path.join(
        pkg_share,
        "config",
        "controller",
        (
            "controller_manager_mock.yaml"
            if use_mock_hardware_value.lower() == "true"
            else "controller_manager.yaml"
        ),
    )

    gpio_config = os.path.join(
        pkg_share, "config", "controller", "agilex_piper_gpio_controller.yaml"
    )

    joint_config = os.path.join(
        pkg_share, "config", "controller", "agilex_piper_joint_position_controller.yaml"
    )

    hand_position_config = os.path.join(
        pkg_share,
        "config",
        "controller",
        "ruiyan_rh2_hand_joint_position_controller.yaml",
    )

    # Core nodes
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="controller_manager",
        output="screen",
        parameters=[
            robot_description,
            controller_config,
            gpio_config,
            hand_position_config,
            joint_config,
        ],
        remappings=[
            ("/controller_manager/robot_description", "/robot_description"),
        ],
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    hand_gripper_action_adapter_node = Node(
        package="dexhand_utils",
        executable="hand_gripper_action_adapter",
        name="hand_gripper_action_adapter",
        output="screen",
        parameters=[
            {
                "action_server_name": "gripper_cmd",
                "gripper_command_topic": "gripper_command",
                "position_controller_topic": "/ruiyan_rh2_hand_joint_position_controller/commands",
                "mapping_config_file": gripper_mapping_value,
                "execution_duration": 2.0,
            }
        ],
    )

    # Spawners
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="joint_state_broadcaster_spawner",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    gpio_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="gpio_controller_spawner",
        output="screen",
        arguments=[
            "agilex_piper_gpio_controller",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    joint_position_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="joint_position_controller_spawner",
        output="screen",
        arguments=[
            "agilex_piper_joint_position_controller",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    hand_position_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="hand_position_controller_spawner",
        output="screen",
        arguments=[
            "ruiyan_rh2_hand_joint_position_controller",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    # Start first spawner after a short delay to allow controller_manager services to come up
    delayed_first_spawner = TimerAction(
        period=2.0,
        actions=[joint_state_broadcaster_spawner],
    )

    # Sequential controller spawning to avoid controller_manager lock contention
    start_gpio_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[gpio_controller_spawner],
        )
    )

    start_joint_after_gpio = RegisterEventHandler(
        OnProcessExit(
            target_action=gpio_controller_spawner,
            on_exit=[joint_position_controller_spawner],
        )
    )

    start_hand_after_joint = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_position_controller_spawner,
            on_exit=[hand_position_controller_spawner],
        )
    )

    return [
        ros2_control_node,
        robot_state_publisher_node,
        hand_gripper_action_adapter_node,
        delayed_first_spawner,
        start_gpio_after_jsb,
        start_joint_after_gpio,
        start_hand_after_joint,
    ]


def generate_launch_description() -> LaunchDescription:
    """Generate launch description for integrated Piper arm and Ruiyan RH2 hand system."""
    # Declare arguments
    use_mock_hardware_arg = DeclareLaunchArgument(
        "use_mock_hardware",
        default_value="false",
        description="Use mock hardware for testing (true/false)",
    )

    arm_speed_arg = DeclareLaunchArgument(
        "arm_speed",
        default_value="10",
        description="Arm speed percentage (1-100)",
    )
    arm_can_interface_arg = DeclareLaunchArgument(
        "arm_can_interface",
        default_value="can2",
        description="CAN interface for arm hardware communication",
    )

    hand_can_interface_arg = DeclareLaunchArgument(
        "hand_can_interface",
        default_value="can0",
        description="CAN interface for hand hardware communication",
    )

    hand_side_arg = DeclareLaunchArgument(
        "hand_side",
        default_value="right",
        description="Which hand to control: left or right",
    )

    hand_speed_arg = DeclareLaunchArgument(
        "hand_speed",
        default_value="1500",
        description="Hand motor speed",
    )

    gripper_mapping_arg = DeclareLaunchArgument(
        "gripper_mapping",
        default_value="rh2_gripper_joint_mapping.yaml",
        description="Gripper mapping configuration",
    )

    camera_mode_arg = DeclareLaunchArgument(
        "camera_mode",
        default_value="eye_in_hand",
        description="Camera mode to select calibration file (empty = none)",
    )

    return LaunchDescription(
        [
            use_mock_hardware_arg,
            arm_can_interface_arg,
            arm_speed_arg,
            hand_can_interface_arg,
            hand_side_arg,
            hand_speed_arg,
            gripper_mapping_arg,
            camera_mode_arg,
            OpaqueFunction(function=launch_setup),
        ]
    )
