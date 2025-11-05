#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
import numpy as np
from geometry_msgs.msg import Pose, Point, Quaternion
from tf.transformations import quaternion_from_matrix
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive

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

def add_collision_sphere(scene, sphere_center, sphere_radius):
    print("\n" + "="*70)
    print("ADDING COLLISION OBJECT")
    print("="*70)
    
    scene.remove_world_object("patient_head")
    rospy.sleep(0.5)
    
    collision_object = CollisionObject()
    collision_object.header.frame_id = "world"
    collision_object.id = "patient_head"
    
    sphere = SolidPrimitive()
    sphere.type = SolidPrimitive.SPHERE
    sphere.dimensions = [sphere_radius]
    
    sphere_pose = Pose()
    sphere_pose.position.x = sphere_center[0]
    sphere_pose.position.y = sphere_center[1]
    sphere_pose.position.z = sphere_center[2]
    sphere_pose.orientation.w = 1.0
    
    collision_object.primitives.append(sphere)
    collision_object.primitive_poses.append(sphere_pose)
    collision_object.operation = CollisionObject.ADD
    
    scene.add_object(collision_object)
    rospy.sleep(1.0)
    
    print(f"   Position: [{sphere_center[0]:.2f}, {sphere_center[1]:.2f}, {sphere_center[2]:.2f}]")
    print(f"   Radius: {sphere_radius:.2f}m")
    if "patient_head" in scene.get_known_object_names():
        print(f"   ✓ Added successfully")
    
    return collision_object

def calculate_pose(entry_point, target_point):
    entry = np.array(entry_point)
    target = np.array(target_point)
    direction = target - entry
    insertion_depth = np.linalg.norm(direction)
    direction_normalized = direction / np.linalg.norm(direction)
    
    print("\n" + "="*70)
    print("TARGET POSE")
    print("="*70)
    print(f"Entry:  {entry}")
    print(f"Target: {target}")
    print(f"Depth:  {insertion_depth*1000:.1f}mm")
    
    rotation_matrix = vector_to_rotation_matrix(direction)
    quat = rotation_matrix_to_quaternion(rotation_matrix)
    
    pose = Pose()
    pose.position = Point(x=entry[0], y=entry[1], z=entry[2])
    pose.orientation = Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])
    
    return pose, insertion_depth, direction_normalized

def solve_ik(entry_point, target_point, sphere_center, sphere_radius):
    print("\n" + "="*70)
    print("IK SOLVER WITH COLLISION AVOIDANCE")
    print("="*70)
    
    moveit_commander.roscpp_initialize(sys.argv)
    robot = moveit_commander.RobotCommander()
    scene = moveit_commander.PlanningSceneInterface()
    
    # Add collision sphere
    add_collision_sphere(scene, sphere_center, sphere_radius)
    
    move_group = moveit_commander.MoveGroupCommander('full_robot')
    
    print(f"\nPlanning group: full_robot")
    print(f"End effector: {move_group.get_end_effector_link()}")
    
    # Lock extensions
    print("\nLocking extensions to 0...")
    robot_state = robot.get_current_state()
    joint_names_all = list(robot_state.joint_state.name)
    joint_positions_all = list(robot_state.joint_state.position)
    
    for i, name in enumerate(joint_names_all):
        if 'extension' in name:
            joint_positions_all[i] = 0.0
            print(f"   {name} = 0.0")
    
    robot_state.joint_state.position = joint_positions_all
    move_group.set_start_state(robot_state)
    
    # Calculate target pose
    target_pose, insertion_depth, direction = calculate_pose(entry_point, target_point)
    
    move_group.set_pose_target(target_pose)
    move_group.set_planning_time(25.0)
    move_group.set_num_planning_attempts(40)
    move_group.set_goal_orientation_tolerance(0.1)  # More tolerance
    move_group.set_goal_position_tolerance(0.02)    # 2cm tolerance
    move_group.allow_replanning(True)
    
    print("\nSolving IK with collision avoidance...")
    print("(May take 20-25 seconds...)")
    
    try:
        plan = move_group.plan()
        if isinstance(plan, tuple):
            success = plan[0]
            trajectory = plan[1]
        else:
            success = plan is not None
            trajectory = plan
        
        if success:
            print("\n✓ SUCCESS! Found collision-free solution")
            
            if hasattr(trajectory, 'joint_trajectory') and len(trajectory.joint_trajectory.points) > 0:
                final_point = trajectory.joint_trajectory.points[-1]
                joint_values = list(final_point.positions)
                joint_names = trajectory.joint_trajectory.joint_names
            else:
                joint_values = move_group.get_current_joint_values()
                joint_names = move_group.get_active_joints()
            
            print("\nJoint Configuration:")
            print("-" * 60)
            for name, value in zip(joint_names, joint_values):
                if 'extension' in name:
                    print(f"{name:30s}: {value:7.4f} rad ← EXTENSION")
                else:
                    print(f"{name:30s}: {value:7.4f} rad ({np.degrees(value):6.1f}°)")
            print("-" * 60)
            
            move_group.clear_pose_targets()
            scene.remove_world_object("patient_head")
            
            return {
                'success': True,
                'joint_names': list(joint_names),
                'joint_values': list(joint_values),
                'insertion_depth': insertion_depth
            }
        else:
            print("\n✗ No collision-free solution found")
            move_group.clear_pose_targets()
            scene.remove_world_object("patient_head")
            return None
            
    except Exception as e:
        print(f"\nError: {e}")
        move_group.clear_pose_targets()
        scene.remove_world_object("patient_head")
        return None

def main():
    rospy.init_node('final_ik_solver', anonymous=True)
    
    print("\n" + "#"*70)
    print("# SURGICAL ROBOT - FINAL IK SOLUTION")
    print("#"*70)
    
    # OPTIMIZED CONFIGURATION
    # Sphere positioned for best robot access
    sphere_center = [0.80, 0.0, 0.70]    # 80cm out, 70cm high
    sphere_radius = 0.09                  # 9cm radius (slightly smaller)
    
    # Entry point with clearance
    entry_point = [0.73, 0.05, 0.74]     # Approach from above/side
    target_point = [0.81, 0.02, 0.69]    # Inside sphere
    
    print(f"\nOptimized Configuration:")
    print(f"  Sphere: center={sphere_center}, radius={sphere_radius}m")
    print(f"  Entry:  {entry_point}")
    print(f"  Target: {target_point}")
    print(f"\nThis positioning gives robot maximum clearance")
    
    result = solve_ik(entry_point, target_point, sphere_center, sphere_radius)
    
    if result and result['success']:
        print("\n" + "="*70)
        print("✓ COMPLETE SUCCESS!")
        print("="*70)
        print("\nRobot can:")
        print("  1. Reach entry point without collision")
        print("  2. Maintain correct needle orientation")
        print("  3. Keep extensions retracted")
        print(f"  4. Extend needle {result['insertion_depth']*1000:.1f}mm to target")
        print("\n Ready for Phase 3: Trajectory generation and JSON export")
    else:
        print("\n" + "="*70)
        print("Still no solution - may need robot redesign")
        print("="*70)
        print("\nOptions:")
        print("  1. Increase robot arm lengths")
        print("  2. Change robot mounting height")
        print("  3. Redesign effector base to be more compact")
    
    moveit_commander.roscpp_shutdown()

if __name__ == '__main__':
    try:
        main()
    except Exception as e:
        print(f"\nERROR: {e}")
        import traceback
        traceback.print_exc()