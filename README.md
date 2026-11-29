# Surgical biopsy robotic arm (ROS Noetic, MoveIt)

A 7-degree-of-freedom robotic arm for needle biopsy, modelled in ROS and configured for motion planning with MoveIt. The arm is mounted on a wall and ends in an extendable needle. The project runs in simulation only; there is no physical hardware.

## Kinematics

Six revolute joints and one prismatic joint, planned together as the MoveIt group `surgical_arm`:

| Joint | Type |
|---|---|
| `joint1_base_rotation` | revolute |
| `joint2_shoulder_pitch` | revolute |
| `joint3_shoulder_roll` | revolute |
| `joint4_elbow_pitch` | revolute |
| `joint5_wrist_pitch` | revolute |
| `joint6_wrist_roll` | revolute |
| `joint7_needle_extension` | prismatic |

The end effector is the needle tip (`tool_tip`). A named `home` pose is defined in the SRDF. Inverse kinematics uses the KDL solver.

## Repository layout

- `src/surgical_robot_moveit_config`: MoveIt configuration generated with the MoveIt Setup Assistant (SRDF, joint limits, kinematics, OMPL, CHOMP and STOMP planner settings, controller configuration, launch files for RViz, Gazebo and joystick control).
- `src/my_robot_description`: URDF package with the wall-mounted and floor-mounted robot models. See the note below.
- `.devcontainer`: Ubuntu 20.04 container with ROS Noetic and GUI forwarding.
- `*.tar.gz`: dated snapshots of working states (floor-mounted, 7-DOF, wall-mounted).

## Requirements

Ubuntu 20.04 with ROS Noetic (`ros-noetic-desktop-full`), MoveIt, and `joint_state_publisher_gui`. Gazebo launch files additionally need `gazebo_ros_control` and `joint_trajectory_controller`.

## Usage

```bash
cd <catkin_workspace>
catkin_make
source devel/setup.bash
roslaunch surgical_robot_moveit_config demo.launch
```

This opens RViz with MoveIt and fake controllers. Other launch files: `demo_gazebo.launch` (Gazebo), `joystick_control.launch` (joystick input), `setup_assistant.launch` (MoveIt Setup Assistant).

## Note on the description package

`src/my_robot_description` is currently recorded in this repository as an empty submodule reference, so a fresh clone does not contain the URDF files. They are included in the snapshot `surgical_robot_wall_mounted_working_20250627_233451.tar.gz` (`src/my_robot_description/urdf/surgical_robot_6dof.urdf` is the wall-mounted model).

## Status

Personal project, June 2025. Planning and visualisation work in simulation; no control of real hardware.
