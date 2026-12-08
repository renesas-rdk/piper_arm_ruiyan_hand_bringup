# piper_arm_ruiyan_hand_bringup

ROS 2 package that provides launch files, controller configurations, and robot descriptions for the integrated Agilex Piper 6-DOF robotic arm with Ruiyan RH2 dexterous hand system. This package contains everything needed to bring up and operate the complete arm-hand assembly.

## Features

- Launch files for the integrated arm-hand system
- Controller configurations for both arm and hand
- Complete robot URDF descriptions for left and right hand configurations
- Support for physical hardware and mock hardware testing
- Gripper command/action adapter for the RH2 hand
- Optional camera calibration injection into robot description
- Display-only launch file for visualization without hardware

## Related Packages
- **agilex_piper_ros2_control**: Hardware interface for the Piper arm
- **ruiyan_rh2_hand_ros2_control**: Hardware interface for the Ruiyan RH2 hand
- **agilex_piper_arm_description**: Visual and kinematic description of the arm
- **ruiyan_rh2_hand_description**: Visual and kinematic description of the hand
- **agilex_piper_utils**: Pose projection and GPIO conversion utilities
- **dexhand_utils**: Gripper action adapter utilities

## Package Layout
- `launch/`: Launch files for the integrated system
- `config/controller/`: Controller configurations for arm and hand
- `config/handeyecalibration/`: Camera pose calibration YAML files
- `config/foxglove/`: Foxglove Studio layouts for visualization
- `urdf/`: Complete robot URDF descriptions and flange macro

## Prerequisites

- ROS 2 (Jazzy or newer) with `ros2_control` and `ros2_controllers` ecosystem
- Cartesian controllers: `cartesian_motion_controller`

- Hardware interface packages:
  - `agilex_piper_ros2_control`
  - `ruiyan_rh2_hand_ros2_control`
- Description packages:
  - `agilex_piper_arm_description`
  - `ruiyan_rh2_hand_description`

For native Cartesian/GPIO mode, also ensure:
- `agilex_piper_utils`
- `dexhand_utils`

## Launch Modes

### Cartesian Controller Launch
Launch the integrated arm-hand system using Cartesian controllers:

```bash
ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_cartesian.launch.py
```

### Native Controller Launch
Launch the integrated arm-hand system using the Piper native controller interface:

```bash
ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_native_cartesian.launch.py
```

### Display Launch (Visualization Only)
Launch for visualization without hardware:
```bash
ros2 launch piper_arm_ruiyan_hand_bringup display_foxglove.launch.py
```

## Launch Arguments

### `piper_arm_ruiyan_hand_cartesian.launch.py`

| Argument | Default | Description |
|----------|---------|-------------|
| `use_mock_hardware` | `false` | Use mock hardware for testing |
| `arm_can_interface` | `can2` | CAN interface for arm communication |
| `hand_can_interface` | `can0` | CAN interface for hand communication |
| `hand_side` | `right` | Hand configuration: `left` or `right` |
| `hand_speed` | `1500` | Hand motor speed |
| `gripper_mapping` | `rh2_gripper_joint_mapping.yaml` | Gripper mapping configuration |
| `camera_mode` | `eye_in_hand` | Camera calibration profile name |

#### Example

```bash
# Physical system with custom interfaces
ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_cartesian.launch.py \
  arm_can_interface:=can1 hand_can_interface:=can2

# Left hand configuration
ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_cartesian.launch.py \
  hand_side:=left

# Simulation mode (no physical hardware)
ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_cartesian.launch.py \
  use_mock_hardware:=true
```

### `piper_arm_ruiyan_hand_native_cartesian.launch.py`

| Argument | Default | Description |
|----------|---------|-------------|
| `arm_can_interface` | `can0` | CAN interface for arm communication |
| `arm_speed` | `10` | Arm speed percentage |
| `hand_can_interface` | `can1` | CAN interface for hand communication |
| `hand_side` | `right` | Hand configuration: `left` or `right` |
| `hand_speed` | `1500` | Hand motor speed |
| `gripper_mapping` | `rh2_gripper_joint_mapping.yaml` | Gripper mapping configuration |
| `camera_mode` | `eye_in_hand` | Camera calibration profile name |

#### Example

```bash
# Physical hardware
ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_native_cartesian.launch.py \
  arm_can_interface:=can0 hand_can_interface:=can1

# Left hand configuration
ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_native_cartesian.launch.py \
  hand_side:=left

# Lower arm speed
ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_native_cartesian.launch.py \
  arm_speed:=25
```

## Controllers

The system starts with:
- **joint_state_broadcaster**: Publishes joint states for both arm and hand
- **agilex_piper_cartesian_motion_controller**: Cartesian space motion control for the arm
- **agilex_piper_gpio_controller**: Native motion control for piper
- **ruiyan_rh2_hand_joint_position_controller**: Direct position control for hand joints

## Robot Descriptions
Complete robot URDF files in `urdf/`:
- `piper_arm_ruiyan_hand_left.urdf.xacro`: Left hand configuration
- `piper_arm_ruiyan_hand_right.urdf.xacro`: Right hand configuration
- `flange_macro.xacro`: Custom flange for mounting interface

Camera calibration parameters may be loaded from:

- `config/handeyecalibration/<camera_mode>.yaml`

Supported fields:
- `position`
- `rpy`
- `connect_link`

## Testing

### Standard Cartesian Control

Send an arm Cartesian target:

```bash
ros2 topic pub --once /agilex_piper_cartesian_motion_controller/target_frame geometry_msgs/msg/PoseStamped "{
  header: {frame_id: 'base_link'},
  pose: {
    position: {x: 0.3, y: 0.0, z: 0.05},
    orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}
  }
}"
```

### Native Cartesian / GPIO Control

Send a Cartesian target pose:

```bash
ros2 topic pub --once /agilex_piper_gpio_controller/target_pose geometry_msgs/msg/PoseStamped "{
  header: {frame_id: 'base_link'},
  pose: {
    position: {x: 0.3, y: 0.0, z: 0.1},
    orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}
  }
}"
```

### Hand Position Control

```bash
# Open hand
ros2 topic pub --once /ruiyan_rh2_hand_joint_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"

#Close hand
ros2 topic pub --once /ruiyan_rh2_hand_joint_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0, 1.2, 1.4, 1.4, 1.4, 1.4]}"
```

### Gripper Command Interface

Action interface:

```bash
ros2 action send_goal /gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {position: [0.025], effort: [10.0]}}"
```

Topic interface:

```bash
ros2 topic pub --once /gripper_command control_msgs/msg/GripperCommand "{position: 0.03, max_effort: 10.0}"
```

## Introspection
After launching, you can inspect the system:
```bash
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic echo /joint_states
```

## Foxglove Studio
Configurations available at `config/foxglove/`:
- `arm_hand_ros2_control.json`: Complete system visualization
- `display_robot.json`: Robot model display

Connect Foxglove Studio to `ws://localhost:8765` after launching.

## Hardware Setup
For physical operation:
1. **Arm**: Connect via CAN interface and configure: `sudo ip link set can0 up type can bitrate 1000000`
2. **Hand**: Connect via communication interface as configured in the hardware interface package

## Notes

- Use `use_mock_hardware:=true` with `piper_arm_ruiyan_hand_cartesian.launch.py` or `piper_arm_ruiyan_hand_joint_position.launch.py` for safe testing without physical hardware.
- `piper_arm_ruiyan_hand_native_cartesian.launch.py` is intended for physical hardware and forces `use_mock_hardware` to `false`.
- Default `hand_side` is `right` in both launch files.
- The `gripper_mapping` argument should point to a valid mapping file accessible by the gripper adapter node.


## License and maintainers
Refer to `package.xml` for license and maintainer information.