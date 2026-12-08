# ********************************************************************************************************************
# Copyright [2025] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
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
- cartesian_motion_controller: Provides Cartesian space motion control for the arm
- hand_position_controller: Provides direct position commands for hand joints
- gpio_controller: Provides extended arm features (administrative control, pose feedback, status monitoring)
- foxglove_bridge: WebSocket bridge for Foxglove Studio visualization

Usage:
  # For physical robot with CAN and serial interfaces:
  ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_native_cartesian.launch.py
  ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_native_cartesian.launch.py arm_can_interface:=can1 hand_can_interface:=can2

  # For right hand configuration:
  ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_native_cartesian.launch.py hand_side:=right

  # For SIMULATION/TESTING without physical hardware (RECOMMENDED for testing):
  ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_cartesian.launch.py use_mock_hardware:=true

  Then connect Foxglove Studio to ws://<foxglove_bridge_ip>:8765

Test Cartesian motion commands in another terminal with:
  ros2 topic pub --once /agilex_piper_gpio_controller/target_pose geometry_msgs/msg/PoseStamped "{
    header: {frame_id: 'base_link'},
    pose: {
      position: {x: 0.3, y: 0.0, z: 0.1},
      orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}
    }
  }"

Test hand position commands:
  ros2 topic pub -1 /ruiyan_rh2_hand_joint_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0, 1.2, 1.4, 1.4, 1.4, 1.4]}"

  # Use standard gripper action interface:
  ros2 action send_goal /gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {position: [0.025], effort: [10.0]}}"

  # Or use simple topic interface:
  ros2 topic pub /gripper_command control_msgs/msg/GripperCommand "{position: 0.03, max_effort: 10.0}"

Test extended arm features with GPIO controller:
  # Enable arm functionality
  ros2 topic pub --once /agilex_piper_gpio_controller/commands
    control_msgs/msg/DynamicInterfaceGroupValues
    "{interface_groups: ['arm_admin'], interface_values: [{interface_names: ['enable_arm'], values: [1.0]}]}"

  # Monitor pose feedback during motion
  ros2 topic echo /agilex_piper_gpio_controller/gpio_states

Observe the integrated system moving in Foxglove Studio.

NOTE: Use 'use_mock_hardware:=true' for simulation or safe testing without physical hardware!
"""

import os
from typing import List

import xacro, yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def list_to_str(items: list, separator: str = " ") -> str:
    """Convert a list of items to a string with a specified separator."""
    string_items = [str(item) for item in items]
    return separator.join(string_items)


def launch_setup(context, *args, **kwargs) -> List[Node]:
    """Setup function to evaluate launch configurations at runtime."""
    # Get launch configurations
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

    # Get package directories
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
            "use_mock_hardware": "false",  # Native control requires physical hardware
            "arm_can_interface": arm_can_interface_value,
            "arm_speed": arm_speed_value,
            "motion_mode": "0",
            "hand_can_interface": hand_can_interface_value,
            "hand_speed": hand_speed_value,
            **camera_description_params,
        },
    ).toxml()

    robot_description = {"robot_description": robot_description_raw}

    # Controller configurations from local package
    controller_config = os.path.join(
        pkg_share, "config", "controller", "controller_manager.yaml"
    )

    gpio_config = os.path.join(
        pkg_share, "config", "controller", "agilex_piper_gpio_controller.yaml"
    )

    joint_position_config = os.path.join(
        pkg_share,
        "config",
        "controller",
        "agilex_piper_joint_position_controller.yaml",
    )

    joint_trajectory_config = os.path.join(
        pkg_share,
        "config",
        "controller",
        "agilex_piper_joint_trajectory_controller.yaml",
    )

    hand_position_config = os.path.join(
        pkg_share,
        "config",
        "controller",
        "ruiyan_rh2_hand_joint_position_controller.yaml",
    )

    # Foxglove bridge launch file
    foxglove_bridge_launch = os.path.join(
        get_package_share_directory("foxglove_bridge"),
        "launch",
        "foxglove_bridge_launch.xml",
    )

    # Nodes
    nodes: List[Node] = [
        # Controller manager for both arm and hand
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            name="controller_manager",
            output="screen",
            parameters=[
                robot_description,
                controller_config,
                gpio_config,
                joint_position_config,
                joint_trajectory_config,
                hand_position_config,
            ],
            remappings=[
                ("/controller_manager/robot_description", "/robot_description"),
            ],
        ),
        # Robot state publisher for combined system
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[robot_description],
        ),
        # Joint state broadcaster (publishes states from both arm and hand)
        Node(
            package="controller_manager",
            executable="spawner",
            name="joint_state_broadcaster_spawner",
            output="screen",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager",
                "/controller_manager",
            ],
        ),
        # GPIO controller for native Cartesian control interface
        Node(
            package="controller_manager",
            executable="spawner",
            name="gpio_controller_spawner",
            output="screen",
            arguments=[
                "agilex_piper_gpio_controller",
                "--controller-manager",
                "/controller_manager",
            ],
        ),
        # Hand position controller
        Node(
            package="controller_manager",
            executable="spawner",
            name="hand_position_controller_spawner",
            output="screen",
            arguments=[
                "ruiyan_rh2_hand_joint_position_controller",
                "--controller-manager",
                "/controller_manager",
            ],
        ),
        # Pose link projector for TCP to tool0 transformation (forward - with hand attached)
        Node(
            package="agilex_piper_utils",
            executable="pose_link_projector",
            name="tcp_to_tool0_projector",
            output="screen",
            parameters=[
                {"base_frame": "base_link"},
                {"source_link": "tcp"},  # TCP link (end of hand)
                {"target_link": "tool0"},  # Tool0 link (arm flange)
            ],
            remappings=[
                ("~/in/pose", "/agilex_piper_gpio_controller/target_pose"),
                ("~/out/pose", "/tool0_target_pose"),  # Feeds pose_to_gpio_converter
            ],
        ),
        # Pose link projector for tool0 to TCP transformation (feedback - with hand attached)
        Node(
            package="agilex_piper_utils",
            executable="pose_link_projector",
            name="tool0_to_tcp_projector",
            output="screen",
            parameters=[
                {"base_frame": "base_link"},
                {"source_link": "tool0"},  # Tool0 link (arm flange)
                {"target_link": "tcp"},  # TCP link (end of hand)
                {"interface_group": "arm_current_pose"},
            ],
            remappings=[
                ("~/in/gpio_states", "/agilex_piper_gpio_controller/gpio_states"),
                ("~/out/pose", "/agilex_piper_gpio_controller/current_pose"),
            ],
        ),
        # Pose to GPIO converter for easy Cartesian control
        Node(
            package="agilex_piper_utils",
            executable="pose_to_gpio_converter",
            name="pose_to_gpio_converter",
            output="screen",
            remappings=[
                (
                    "target_pose",
                    "/tool0_target_pose",
                ),  # Always use projected pose with hand
                ("gpio_commands", "/agilex_piper_gpio_controller/commands"),
            ],
        ),
        # Hand gripper action adapter for gripper command interface
        Node(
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
                    "execution_duration": 1.0,
                }
            ],
        ),
    ]

    return nodes


def generate_launch_description() -> LaunchDescription:
    """Generate launch description for integrated Piper arm and Ruiyan RH2 hand system."""
    # Declare arguments
    arm_can_interface_arg = DeclareLaunchArgument(
        "arm_can_interface",
        default_value="can0",
        description="CAN interface for arm hardware communication",
    )

    arm_speed_arg = DeclareLaunchArgument(
        "arm_speed", default_value="10", description="Arm speed percentage (1-100)"
    )

    hand_can_interface_arg = DeclareLaunchArgument(
        "hand_can_interface",
        default_value="can1",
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
