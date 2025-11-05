# Surgical Biopsy Robot - Version 2

Brain biopsy surgical robot with inverse kinematics and trajectory planning.

## Features

- 7-DOF surgical robot for brain biopsy procedures
- Inverse kinematics solver for needle positioning
- Collision avoidance with patient head
- Trajectory generation and JSON export for Unity
- MoveIt integration for motion planning

## Robot Specifications

- **Base**: Wall-mounted at 70cm height
- **First arm**: 40cm with mesh/truss design
- **Second arm**: 40cm parallel configuration
- **Effector**: Cylindrical base with spherical wrist
- **Needle**: Extendable up to 10cm

## Files

- `urdf/` - Robot URDF model
- `launch/` - Launch files for visualization
- `scripts/` - Python IK solver and trajectory generation
- `moveit_config/` - MoveIt configuration package
- `demo_trajectory.json` - Sample trajectory for Unity demo

## Quick Start

### Visualize Robot
```bash
roslaunch surgical_biopsy_robot display.launch
```

### Run MoveIt Demo
```bash
roslaunch surgical_biopsy_robot_moveit_config demo.launch
```

### Generate Trajectory
```bash
cd scripts
python3 generate_trajectory.py
```

This creates a JSON file at `/tmp/surgical_robot_trajectory.json` ready for Unity.

## Demo Configuration

The guaranteed working demo case:
- **Entry point**: [0.75, 0.05, 0.65]
- **Target point**: [0.78, 0.03, 0.62]
- **Insertion depth**: 46.9 mm
- **Sphere position**: [0.82, -0.15, 0.6] (radius: 10cm)

## Unity Integration

1. Load `urdf/surgical_robot.urdf` in Unity
2. Import `demo_trajectory.json`
3. Animate using waypoint timestamps and joint positions
4. Use ROSBridge for real-time control (optional)

## Scripts

- `calculate_needle_pose.py` - Calculate required needle pose from entry/target points
- `solve_needle_ik.py` - Solve inverse kinematics
- `solve_demo.py` - Demo case with guaranteed solution
- `generate_trajectory.py` - Generate complete surgical trajectory
- `visualize_target.py` - Visualize target points in RViz

## Development Notes

- Extensions locked to 0 during planning (retracted position)
- Slow insertion speed: ~9.4 mm/s for safety
- Total procedure time: ~33 seconds
- 60 waypoints for smooth motion

## Future Improvements

- [ ] Add more demo cases with different approach angles
- [ ] Implement full collision avoidance for all scenarios
- [ ] Add force feedback simulation
- [ ] Optimize robot design for larger workspace
- [ ] Add emergency stop procedures

## Original Version

See branch `main` for the original robot arm version.
