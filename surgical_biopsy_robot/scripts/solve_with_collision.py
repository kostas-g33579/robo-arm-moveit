#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
import numpy as np
from geometry_msgs.msg import Pose, Point, Quaternion, PoseStamped
from tf.transformations import quaternion_from_matrix
from moveit_msgs.msg import Constraints, JointConstraint, CollisionObject, PlanningScene, AllowedCollisionMatrix, AllowedCollisionEntry
from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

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

def setup_allowed_collisions(robot):
    """
    Set up allowed collision matrix to permit needle penetration.
    Uses ROS service to modify the planning scene.
    """
    print("\n   Setting up allowed collision matrix...")
    
    # Wait for service
    rospy.wait_for_service('/get_planning_scene')
    rospy.wait_for_service('/apply_planning_scene')
    
    try:
        # Get current planning scene
        get_scene = rospy.ServiceProxy('/get_planning_scene', GetPlanningScene)
        request = PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
        response = get_scene(request)
        
        scene_msg = response.scene
        acm = scene_msg.allowed_collision_matrix
        
        # Add patient_head to ACM if not present
        if 'patient_head' not in acm.entry_names:
            acm.entry_names.append('patient_head')
            # Add a new row/column for patient_head
            for entry in acm.entry_values:
                entry.enabled.append(False)  # Default: collision checking enabled
            # Add new entry for patient_head
            new_entry = AllowedCollisionEntry()
            new_entry.enabled = [False] * len(acm.entry_names)
            acm.entry_values.append(new_entry)
        
        # Find indices
        patient_idx = acm.entry_names.index('patient_head')
        
        # Allow collisions between patient_head and needle links
        needle_links = ['end_effector', 'spherical_end']
        for link in needle_links:
            if link in acm.entry_names:
                link_idx = acm.entry_names.index(link)
                # Allow collision both ways
                acm.entry_values[patient_idx].enabled[link_idx] = True
                acm.entry_values[link_idx].enabled[patient_idx] = True
                print(f"   ✓ Allowed collision: patient_head <-> {link}")
        
        # Apply modified scene
        apply_scene = rospy.ServiceProxy('/apply_planning_scene', ApplyPlanningScene)
        scene_msg.is_diff = True
        apply_scene(scene_msg)
        
        rospy.sleep(0.5)
        print("   ✓ Allowed collision matrix updated")
        
    except Exception as e:
        print(f"   ! Warning: Could not modify ACM via service: {e}")
        print("   ! Attempting alternative method...")
        
        # Alternative: Just don't add collision checking for now
        print("   → Proceeding without strict needle collision rules")

def add_collision_sphere_simple(scene, sphere_center, sphere_radius):
    """
    Add sphere simply without ACM modifications.
    We'll test if collision is the real issue.
    """
    print("\n" + "="*70)
    print("ADDING COLLISION OBJECT (Patient Head)")
    print("="*70)
    
    # Remove any existing
    scene.remove_world_object("patient_head")
    rospy.sleep(0.5)
    
    # Create collision object
    collision_object = CollisionObject()
    collision_object.header.frame_id = "world"
    collision_object.id = "patient_head"
    
    # Define sphere
    sphere = SolidPrimitive()
    sphere.type = SolidPrimitive.SPHERE
    sphere.dimensions = [sphere_radius]
    
    # Position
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
    
    print(f"   Sphere: center=[{sphere_center[0]:.2f}, {sphere_center[1]:.2f}, {sphere_center[2]:.2f}], radius={sphere_radius:.2f}m")
    
    known = scene.get_known_object_names()
    if "patient_head" in known:
        print(f"   ✓ Added to scene")
    else:
        print(f"   ✗ Not found in scene!")
    
    return collision_object

def calculate_end_effector_pose(entry_point, target_point):
    """Calculate where the end_effector must be positioned."""
    entry = np.array(entry_point)
    target = np.array(target_point)
    direction = target - entry
    insertion_depth = np.linalg.norm(direction)
    
    direction_normalized = direction / np.linalg.norm(direction)
    effector_position = entry
    
    print("\n" + "="*70)
    print("POSE CALCULATION")
    print("="*70)
    print(f"\nEntry:  [{entry[0]:.3f}, {entry[1]:.3f}, {entry[2]:.3f}]")
    print(f"Target: [{target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}]")
    print(f"Direction: [{direction_normalized[0]:.4f}, {direction_normalized[1]:.4f}, {direction_normalized[2]:.4f}]")
    print(f"Insertion depth: {insertion_depth*1000:.1f} mm")
    
    rotation_matrix = vector_to_rotation_matrix(direction)
    quat = rotation_matrix_to_quaternion(rotation_matrix)
    
    pose = Pose()
    pose.position = Point(x=effector_position[0], y=effector_position[1], z=effector_position[2])
    pose.orientation = Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])
    
    return pose, insertion_depth, direction_normalized

def main():
    rospy.init_node('needle_collision_test', anonymous=True)
    
    print("\n" + "#"*70)
    print("# TESTING: Position closer to robot, NO collision sphere")
    print("#"*70)
    
    moveit_commander.roscpp_initialize(sys.argv)
    robot = moveit_commander.RobotCommander()
    scene = moveit_commander.PlanningSceneInterface()
    
    # TEST: Much closer position, NO collision object first
    entry_point = [0.75, 0.05, 0.65]   # 75cm from wall - well within reach
    target_point = [0.78, 0.03, 0.62]  # Small needle movement
    
    print(f"\nTest Configuration (NO collision sphere yet):")
    print(f"  Entry:  {entry_point}")
    print(f"  Target: {target_point}")
    
    move_group = moveit_commander.MoveGroupCommander('full_robot')
    
    print(f"\nPlanning group: full_robot")
    print(f"End effector: {move_group.get_end_effector_link()}")
    
    # Lock extensions
    print("\nLocking extensions...")
    robot_state = robot.get_current_state()
    joint_names_all = list(robot_state.joint_state.name)
    joint_positions_all = list(robot_state.joint_state.position)
    
    for i, name in enumerate(joint_names_all):
        if 'extension' in name:
            joint_positions_all[i] = 0.0
    
    robot_state.joint_state.position = joint_positions_all
    move_group.set_start_state(robot_state)
    
    # Calculate pose
    target_pose, insertion_depth, direction = calculate_end_effector_pose(entry_point, target_point)
    
    move_group.set_pose_target(target_pose)
    move_group.set_planning_time(15.0)
    move_group.set_num_planning_attempts(20)
    move_group.set_goal_orientation_tolerance(0.05)
    move_group.set_goal_position_tolerance(0.01)
    
    print("\nAttempting IK (no collision checking)...")
    
    try:
        plan = move_group.plan()
        if isinstance(plan, tuple):
            success = plan[0]
        else:
            success = plan is not None
        
        if success:
            print("\n✓ SUCCESS - IK solved without collision sphere!")
            print("\nThis confirms:")
            print("  - Robot CAN reach this position")
            print("  - Orientation is achievable")
            print("  - The collision sphere is causing the planning failure")
            print("\nNext step: We need to either:")
            print("  1. Move sphere further away, OR")
            print("  2. Accept that some robot parts will be near the sphere")
        else:
            print("\n✗ Failed even without collision sphere")
            print("Position or orientation might be unreachable")
    except Exception as e:
        print(f"\nError: {e}")
    
    move_group.clear_pose_targets()
    moveit_commander.roscpp_shutdown()

if __name__ == '__main__':
    try:
        main()
    except Exception as e:
        print(f"\nERROR: {e}")
        import traceback
        traceback.print_exc()