#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
import numpy as np
import json
from geometry_msgs.msg import Pose, Point, Quaternion
from tf.transformations import quaternion_from_matrix

def vector_to_rotation_matrix(direction_vector):
    direction = np.array(direction_vector)
    direction = direction / np.linalg.norm(direction)
    x_axis = direction
    if abs(direction[2]) < 0.9:
        up = np.array([0, 0, 1])
    else:
        up = np.array([0, 1, 0])
    y_axis = np.cross(up, x_axis)
    y_axis = y_axis / np.linalg.norm(y_axis)
    z_axis = np.cross(x_axis, y_axis)
    rotation_matrix = np.column_stack([x_axis, y_axis, z_axis])
    return rotation_matrix

def rotation_matrix_to_quaternion(R):
    T = np.eye(4)
    T[:3, :3] = R
    quat = quaternion_from_matrix(T)
    return quat

def calculate_pose(entry_point, target_point):
    entry = np.array(entry_point)
    target = np.array(target_point)
    direction = target - entry
    insertion_depth = np.linalg.norm(direction)
    direction_normalized = direction / np.linalg.norm(direction)
    
    rotation_matrix = vector_to_rotation_matrix(direction)
    quat = rotation_matrix_to_quaternion(rotation_matrix)
    
    pose = Pose()
    pose.position = Point(x=entry[0], y=entry[1], z=entry[2])
    pose.orientation = Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])
    
    return pose, insertion_depth, direction_normalized

def generate_full_trajectory():
    """
    Generate complete trajectory for surgical procedure:
    1. Home position → Entry point
    2. Needle extension to target
    3. Retract needle
    4. Return to home
    """
    rospy.init_node('trajectory_generator', anonymous=True)
    
    print("\n" + "#"*70)
    print("# TRAJECTORY GENERATION FOR UNITY")
    print("#"*70)
    
    moveit_commander.roscpp_initialize(sys.argv)
    robot = moveit_commander.RobotCommander()
    move_group = moveit_commander.MoveGroupCommander('full_robot')
    
    # Demo configuration
    entry_point = [0.75, 0.05, 0.65]
    target_point = [0.78, 0.03, 0.62]
    
    print(f"\nConfiguration:")
    print(f"  Entry:  {entry_point}")
    print(f"  Target: {target_point}")
    
    # Calculate target pose
    target_pose, insertion_depth, direction = calculate_pose(entry_point, target_point)
    
    print(f"  Insertion depth: {insertion_depth*1000:.1f} mm")
    
    # PHASE 1: Plan from current position to entry point
    print("\n" + "="*70)
    print("PHASE 1: Planning approach to entry point")
    print("="*70)
    
    move_group.set_pose_target(target_pose)
    move_group.set_planning_time(15.0)
    
    print("Planning...")
    plan = move_group.plan()
    
    if isinstance(plan, tuple):
        success = plan[0]
        approach_trajectory = plan[1]
    else:
        success = plan is not None
        approach_trajectory = plan
    
    if not success:
        print("✗ Failed to plan approach")
        return None
    
    print("✓ Approach trajectory generated")
    
    # Extract trajectory points
    trajectory_data = {
        'metadata': {
            'robot_name': 'surgical_biopsy_robot',
            'entry_point': entry_point,
            'target_point': target_point,
            'insertion_depth_mm': insertion_depth * 1000,
            'procedure_phases': ['approach', 'insertion', 'retraction', 'return']
        },
        'phases': []
    }
    
    # PHASE 1: Approach trajectory
    if hasattr(approach_trajectory, 'joint_trajectory'):
        joint_traj = approach_trajectory.joint_trajectory
        joint_names = joint_traj.joint_names
        
        approach_waypoints = []
        for i, point in enumerate(joint_traj.points):
            waypoint = {
                'time': float(point.time_from_start.to_sec()),
                'joints': {}
            }
            for name, position in zip(joint_names, point.positions):
                waypoint['joints'][name] = float(position)
            approach_waypoints.append(waypoint)
        
        trajectory_data['phases'].append({
            'name': 'approach',
            'description': 'Move robot from home to entry point',
            'duration_sec': approach_waypoints[-1]['time'] if approach_waypoints else 0,
            'waypoints': approach_waypoints
        })
        
        print(f"  Waypoints: {len(approach_waypoints)}")
        print(f"  Duration: {approach_waypoints[-1]['time']:.2f} seconds")
        
        # Get final joint state
        final_joints = approach_waypoints[-1]['joints']
    else:
        print("✗ Could not extract trajectory")
        return None
    
    # PHASE 2: Needle insertion (slow extension)
    print("\n" + "="*70)
    print("PHASE 2: Generating needle insertion motion")
    print("="*70)
    
    insertion_duration = 5.0  # 5 seconds for insertion (very slow)
    insertion_steps = 20  # 20 waypoints for smooth motion
    
    # Get current needle extension value
    needle_start = final_joints.get('needle_extension', 0.0)
    needle_target = needle_start + insertion_depth  # Extend by insertion depth
    
    insertion_waypoints = []
    for i in range(insertion_steps + 1):
        t = i / insertion_steps
        waypoint = {
            'time': final_joints['time'] if 'time' in final_joints else approach_waypoints[-1]['time'] + t * insertion_duration,
            'joints': final_joints.copy()
        }
        # Interpolate needle extension
        waypoint['joints']['needle_extension'] = needle_start + t * (needle_target - needle_start)
        waypoint['time'] = approach_waypoints[-1]['time'] + t * insertion_duration
        insertion_waypoints.append(waypoint)
    
    trajectory_data['phases'].append({
        'name': 'insertion',
        'description': 'Slowly extend needle to target',
        'duration_sec': insertion_duration,
        'extension_mm': insertion_depth * 1000,
        'speed_mm_per_sec': (insertion_depth * 1000) / insertion_duration,
        'waypoints': insertion_waypoints
    })
    
    print(f"  Extension: {insertion_depth*1000:.1f} mm")
    print(f"  Speed: {(insertion_depth*1000)/insertion_duration:.2f} mm/s")
    print(f"  Duration: {insertion_duration:.1f} seconds")
    print(f"  Waypoints: {len(insertion_waypoints)}")
    
    # PHASE 3: Needle retraction
    print("\n" + "="*70)
    print("PHASE 3: Generating needle retraction")
    print("="*70)
    
    retraction_duration = 3.0  # 3 seconds to retract
    retraction_steps = 15
    
    retraction_waypoints = []
    for i in range(retraction_steps + 1):
        t = i / retraction_steps
        waypoint = {
            'time': insertion_waypoints[-1]['time'] + t * retraction_duration,
            'joints': final_joints.copy()
        }
        # Interpolate needle retraction
        waypoint['joints']['needle_extension'] = needle_target - t * insertion_depth
        retraction_waypoints.append(waypoint)
    
    trajectory_data['phases'].append({
        'name': 'retraction',
        'description': 'Retract needle back to entry point',
        'duration_sec': retraction_duration,
        'waypoints': retraction_waypoints
    })
    
    print(f"  Duration: {retraction_duration:.1f} seconds")
    print(f"  Waypoints: {len(retraction_waypoints)}")
    
    # PHASE 4: Return to home (optional - can add later)
    print("\n" + "="*70)
    print("PHASE 4: Return to home (TODO)")
    print("="*70)
    print("  (Can be added later if needed)")
    
    # Calculate total stats
    total_time = (approach_waypoints[-1]['time'] if approach_waypoints else 0) + insertion_duration + retraction_duration
    total_waypoints = len(approach_waypoints) + len(insertion_waypoints) + len(retraction_waypoints)
    
    trajectory_data['summary'] = {
        'total_duration_sec': total_time,
        'total_waypoints': total_waypoints,
        'phases_count': len(trajectory_data['phases'])
    }
    
    print("\n" + "="*70)
    print("TRAJECTORY GENERATION COMPLETE")
    print("="*70)
    print(f"\nSummary:")
    print(f"  Total duration: {total_time:.2f} seconds")
    print(f"  Total waypoints: {total_waypoints}")
    print(f"  Phases: {len(trajectory_data['phases'])}")
    
    # Save to JSON
    output_file = '/tmp/surgical_robot_trajectory.json'
    with open(output_file, 'w') as f:
        json.dump(trajectory_data, f, indent=2)
    
    print(f"\n✓ Saved to: {output_file}")
    print("\nJSON structure:")
    print("  - metadata: robot info, points, depth")
    print("  - phases: [approach, insertion, retraction]")
    print("  - each phase has: waypoints with joint positions and timestamps")
    
    move_group.clear_pose_targets()
    moveit_commander.roscpp_shutdown()
    
    return trajectory_data

if __name__ == '__main__':
    try:
        result = generate_full_trajectory()
        
        if result:
            print("\n" + "="*70)
            print("  SUCCESS - Ready for Unity!")
            print("="*70)
            print("\nNext steps:")
            print("  1. Copy /tmp/surgical_robot_trajectory.json to Unity project")
            print("  2. Also copy the URDF file")
            print("  3. Use ROSBridge or load JSON directly in Unity")
            print("  4. Animate robot using the waypoints")
        else:
            print("\n  Trajectory generation failed")
            
    except Exception as e:
        print(f"\nERROR: {e}")
        import traceback
        traceback.print_exc()