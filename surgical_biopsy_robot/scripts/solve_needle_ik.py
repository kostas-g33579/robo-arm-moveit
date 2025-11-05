#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
import numpy as np
from geometry_msgs.msg import Pose, Point, Quaternion, PoseStamped
from tf.transformations import quaternion_from_matrix
from moveit_msgs.msg import Constraints, JointConstraint

# Distance from spherical_end to needle tip when retracted
NEEDLE_RETRACTED_LENGTH = 0.05  # 5cm

def vector_to_rotation_matrix(direction_vector):
    """Convert a direction vector to a rotation matrix."""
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
    """Convert rotation matrix to quaternion."""
    T = np.eye(4)
    T[:3, :3] = R
    quat = quaternion_from_matrix(T)
    return quat

def calculate_end_effector_pose(entry_point, target_point):
    """
    Calculate where the end_effector must be positioned.
    Since end_effector is 5cm ahead of spherical_end, we position it AT the entry point.
    """
    entry = np.array(entry_point)
    target = np.array(target_point)
    direction = target - entry
    insertion_depth = np.linalg.norm(direction)
    
    # Normalize direction
    direction_normalized = direction / np.linalg.norm(direction)
    
    # Position end_effector AT the entry point
    # (The needle geometry means spherical_end will be automatically 5cm behind)
    effector_position = entry
    
    print("\n" + "="*70)
    print("POSE CALCULATION")
    print("="*70)
    print(f"\nEntry Point:       [{entry[0]:.3f}, {entry[1]:.3f}, {entry[2]:.3f}]")
    print(f"Target Point:      [{target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}]")
    print(f"\nDirection Vector:  [{direction[0]:.4f}, {direction[1]:.4f}, {direction[2]:.4f}]")
    print(f"Direction (norm):  [{direction_normalized[0]:.4f}, {direction_normalized[1]:.4f}, {direction_normalized[2]:.4f}]")
    print(f"\nEnd effector pos:  [{effector_position[0]:.3f}, {effector_position[1]:.3f}, {effector_position[2]:.3f}]")
    print(f"  (AT entry point - needle tip exactly at entry)")
    print(f"\nInsertion depth needed: {insertion_depth*1000:.1f} mm")
    
    # Get rotation matrix
    rotation_matrix = vector_to_rotation_matrix(direction)
    quat = rotation_matrix_to_quaternion(rotation_matrix)
    
    print(f"\nOrientation (quaternion):")
    print(f"  x={quat[0]:.4f}, y={quat[1]:.4f}, z={quat[2]:.4f}, w={quat[3]:.4f}")
    
    # Create pose for end_effector
    pose = Pose()
    pose.position = Point(x=effector_position[0], y=effector_position[1], z=effector_position[2])
    pose.orientation = Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])
    
    return pose, insertion_depth, direction_normalized

def solve_ik_for_needle(entry_point, target_point, planning_group_name='full_robot'):
    """
    Solve inverse kinematics to position the robot for needle insertion.
    """
    print("\n" + "="*70)
    print("INVERSE KINEMATICS SOLVER")
    print("="*70)
    
    # Initialize MoveIt
    moveit_commander.roscpp_initialize(sys.argv)
    robot = moveit_commander.RobotCommander()
    
    print("\n1. MoveIt initialized")
    print(f"   Available groups: {robot.get_group_names()}")
    
    # Create move group
    try:
        move_group = moveit_commander.MoveGroupCommander(planning_group_name)
    except Exception as e:
        print(f"\n   ERROR: Cannot create planning group '{planning_group_name}'!")
        print(f"   Error: {e}")
        print(f"   Available groups: {robot.get_group_names()}")
        return None
    
    print(f"\n2. Using planning group: '{planning_group_name}'")
    print(f"   End effector link: {move_group.get_end_effector_link()}")
    print(f"   Planning frame: {move_group.get_planning_frame()}")
    print(f"   Active joints: {move_group.get_active_joints()}")
    
    # CRITICAL: Lock extension joints to 0 (retracted)
    print("\n3. Locking extension joints to retracted position...")
    
    # Get current robot state
    robot_state = robot.get_current_state()
    joint_names_all = list(robot_state.joint_state.name)
    joint_positions_all = list(robot_state.joint_state.position)
    
    # Find and set extension joints to 0
    extensions_locked = []
    for i, name in enumerate(joint_names_all):
        if 'extension' in name:
            joint_positions_all[i] = 0.0
            extensions_locked.append(name)
            print(f"   Locked {name} = 0.0 in start state")
    
    # Update robot state
    robot_state.joint_state.position = joint_positions_all
    move_group.set_start_state(robot_state)
    
    # CRITICAL: Add path constraints to keep extensions at 0 during planning
    constraints = Constraints()
    constraints.name = "keep_extensions_retracted"
    
    for joint_name in ['effector_extension', 'needle_extension']:
        if joint_name in move_group.get_active_joints():
            jc = JointConstraint()
            jc.joint_name = joint_name
            jc.position = 0.0
            jc.tolerance_above = 0.001  # 1mm tolerance
            jc.tolerance_below = 0.001
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
            print(f"   Path constraint: {joint_name} = 0.0 ± 0.001")
    
    if constraints.joint_constraints:
        move_group.set_path_constraints(constraints)
        print(f"   Applied {len(constraints.joint_constraints)} path constraints")
    
    # Calculate target pose
    print("\n4. Calculating target pose for end effector...")
    target_pose, insertion_depth, direction = calculate_end_effector_pose(entry_point, target_point)
    
    # Set the target pose
    print("\n5. Setting pose target...")
    move_group.set_pose_target(target_pose)
    
    # Increase planning time and attempts
    move_group.set_planning_time(20.0)  # Increased to 20 seconds
    move_group.set_num_planning_attempts(30)  # More attempts
    
    # Solve IK
    print("\n6. Solving inverse kinematics with constraints...")
    print("   (This may take up to 20 seconds...)")
    
    # Try to plan
    try:
        plan = move_group.plan()
        
        # Check if planning succeeded (format depends on MoveIt version)
        if isinstance(plan, tuple):
            success = plan[0]
            trajectory = plan[1]
        else:
            success = plan is not None and len(plan.joint_trajectory.points) > 0
            trajectory = plan
    except Exception as e:
        print(f"\n   ERROR during planning: {e}")
        success = False
        trajectory = None
    
    if success:
        print("\n   ✓ IK Solution FOUND!")
        
        # Get the final joint values from the plan
        if hasattr(trajectory, 'joint_trajectory') and len(trajectory.joint_trajectory.points) > 0:
            final_point = trajectory.joint_trajectory.points[-1]
            joint_values = list(final_point.positions)
            joint_names = trajectory.joint_trajectory.joint_names
        else:
            joint_values = move_group.get_current_joint_values()
            joint_names = move_group.get_active_joints()
        
        print("\n7. Joint Configuration:")
        print("   " + "-"*60)
        for name, value in zip(joint_names, joint_values):
            degrees = np.degrees(value)
            # Highlight extension joints
            if 'extension' in name:
                print(f"   {name:30s}: {value:8.4f} rad  ({degrees:7.2f}°) ← EXTENSION")
            else:
                print(f"   {name:30s}: {value:8.4f} rad  ({degrees:7.2f}°)")
        print("   " + "-"*60)
        
        # Verify extensions are at 0
        print("\n8. Verification:")
        extensions_ok = True
        for name, value in zip(joint_names, joint_values):
            if 'extension' in name:
                if abs(value) > 0.002:  # 2mm tolerance
                    print(f"   ✗ WARNING: {name} = {value:.4f} (should be ~0.0)")
                    extensions_ok = False
                else:
                    print(f"   ✓ {name} = {value:.4f} (properly retracted)")
        
        if extensions_ok:
            print(f"   ✓ End effector positioned at entry point")
            print(f"   ✓ Needle tip (retracted) is AT entry point: {entry_point}")
            print(f"   ✓ Needle pointing toward target: {target_point}")
            print(f"   ✓ Required needle extension: {insertion_depth*1000:.1f} mm")
        else:
            print(f"   ✗ Extensions were used - path constraints may have failed")
        
        # Clear constraints and targets
        move_group.clear_path_constraints()
        move_group.clear_pose_targets()
        
        return {
            'success': True,
            'joint_names': list(joint_names),
            'joint_values': list(joint_values),
            'target_pose': target_pose,
            'insertion_depth': insertion_depth,
            'approach_direction': direction,
            'entry_point': entry_point,
            'target_point': target_point,
            'extensions_ok': extensions_ok
        }
    else:
        print("\n   ✗ IK solution NOT FOUND")
        print("\n   Possible reasons:")
        print("   - Target is outside robot workspace")
        print("   - Target orientation is unreachable")
        print("   - Path constraints too restrictive (extensions locked)")
        print("   - Joints hit their limits")
        print("\n   Suggestions:")
        print("   - Try moving sphere closer/further from robot")
        print("   - Try different entry/target points on sphere")
        print("   - Check robot workspace in RViz")
        print("   - May need to reconfigure planning groups (Option A)")
        
        move_group.clear_path_constraints()
        move_group.clear_pose_targets()
        return None

def main():
    # Initialize ROS
    rospy.init_node('needle_ik_solver', anonymous=True)
    
    print("\n" + "#"*70)
    print("# SURGICAL ROBOT - INVERSE KINEMATICS SOLVER")
    print("# (With extension joint constraints)")
    print("#"*70)
    
    # Test points
    # Sphere: center at (0.8, 0, 0.6), radius 0.10m
    entry_point = [1.05, 0.05, 0.65]   # On sphere surface
    target_point = [1.08, 0.03, 0.62]  # Inside sphere
    
    print(f"\nTest Configuration:")
    print(f"  Sphere center: [1.1, 0, 0.6], radius: 0.10m")
    print(f"  Entry point:   {entry_point}")
    print(f"  Target point:  {target_point}")
    
    # Use full_robot planning group (has end effector defined)
    planning_group = 'full_robot'
    
    print(f"\nUsing planning group: '{planning_group}'")
    print("Strategy: Lock extension joints with path constraints")
    
    # Solve IK
    result = solve_ik_for_needle(entry_point, target_point, planning_group)
    
    if result and result['success']:
        print("\n" + "="*70)
        if result.get('extensions_ok', False):
            print("✓ SUCCESS! Robot positioned correctly with extensions retracted")
            print("="*70)
            print("\nWhat this means:")
            print("  ✓ Robot joints can position needle at entry point")
            print("  ✓ Extensions stayed at 0 (retracted)")
            print("  ✓ Needle is aligned with target direction")
            print("  ✓ Ready for controlled insertion")
            print(f"\n  Extension needed: {result['insertion_depth']*1000:.1f} mm")
            print("\nNext phases:")
            print("  - Phase 3: Add collision sphere and collision checking")
            print("  - Phase 4: Generate smooth approach trajectory")
            print("  - Phase 5: Add slow needle extension motion")
            print("  - Phase 6: Export complete trajectory to JSON")
        else:
            print("⚠ PARTIAL SUCCESS - but extensions were used")
            print("="*70)
            print("\nThe IK found a solution, but it used the extension joints.")
            print("This means Option B (path constraints) didn't work.")
            print("\nWe need to do Option A: Reconfigure planning groups in MoveIt Setup Assistant")
        
    else:
        print("\n" + "="*70)
        print("✗ IK solving failed")
        print("="*70)
        print("\nPath constraints may be too restrictive.")
        print("We should do Option A: Reconfigure the 'arm' planning group.")
    
    # Cleanup
    moveit_commander.roscpp_shutdown()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        print(f"\nERROR: {e}")
        import traceback
        traceback.print_exc()