#!/usr/bin/env python3
import numpy as np
import rospy
from geometry_msgs.msg import Pose, Point, Quaternion
from tf.transformations import quaternion_from_matrix

def vector_to_rotation_matrix(direction_vector):
    """
    Convert a direction vector to a rotation matrix.
    The vector will be aligned with the X-axis of the frame (needle direction).
    """
    # Normalize the direction vector
    direction = np.array(direction_vector)
    direction = direction / np.linalg.norm(direction)
    
    # We want this direction to be our X-axis (needle extends along X)
    x_axis = direction
    
    # Choose an arbitrary perpendicular vector for Y-axis
    # Use world Z-axis as reference, unless our direction IS the Z-axis
    if abs(direction[2]) < 0.9:  # Not pointing straight up/down
        up = np.array([0, 0, 1])
    else:  # Pointing mostly up/down, use Y-axis as reference
        up = np.array([0, 1, 0])
    
    # Y-axis is perpendicular to both X and the up vector
    y_axis = np.cross(up, x_axis)
    y_axis = y_axis / np.linalg.norm(y_axis)
    
    # Z-axis completes the right-handed coordinate system
    z_axis = np.cross(x_axis, y_axis)
    
    # Create rotation matrix [X Y Z] as columns
    rotation_matrix = np.column_stack([x_axis, y_axis, z_axis])
    
    return rotation_matrix

def rotation_matrix_to_quaternion(R):
    """
    Convert a 3x3 rotation matrix to a quaternion.
    Uses ROS tf convention (x, y, z, w)
    """
    # Create 4x4 homogeneous transformation matrix
    T = np.eye(4)
    T[:3, :3] = R
    
    # Convert to quaternion using tf
    quat = quaternion_from_matrix(T)
    return quat  # Returns [x, y, z, w]

def calculate_needle_pose(entry_point, target_point):
    """
    Calculate the pose (position + orientation) the needle must have
    to be at the entry point and pointing toward the target.
    
    Args:
        entry_point: [x, y, z] coordinates where needle enters
        target_point: [x, y, z] coordinates of the tumor
    
    Returns:
        pose: geometry_msgs/Pose with position and orientation
    """
    # Calculate direction vector from entry to target
    entry = np.array(entry_point)
    target = np.array(target_point)
    direction = target - entry
    
    # Distance from entry to target
    insertion_depth = np.linalg.norm(direction)
    
    print("\n" + "="*60)
    print("NEEDLE POSE CALCULATION")
    print("="*60)
    print(f"\nEntry Point:  [{entry[0]:.3f}, {entry[1]:.3f}, {entry[2]:.3f}]")
    print(f"Target Point: [{target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}]")
    print(f"\nDirection Vector: [{direction[0]:.4f}, {direction[1]:.4f}, {direction[2]:.4f}]")
    print(f"Insertion Depth Required: {insertion_depth*1000:.1f} mm")
    
    # Get rotation matrix that aligns needle (X-axis) with direction vector
    rotation_matrix = vector_to_rotation_matrix(direction)
    
    print("\nRotation Matrix (needle frame):")
    print(f"  X-axis (needle): [{rotation_matrix[0,0]:.4f}, {rotation_matrix[1,0]:.4f}, {rotation_matrix[2,0]:.4f}]")
    print(f"  Y-axis:          [{rotation_matrix[0,1]:.4f}, {rotation_matrix[1,1]:.4f}, {rotation_matrix[2,1]:.4f}]")
    print(f"  Z-axis:          [{rotation_matrix[0,2]:.4f}, {rotation_matrix[1,2]:.4f}, {rotation_matrix[2,2]:.4f}]")
    
    # Convert rotation matrix to quaternion
    quat = rotation_matrix_to_quaternion(rotation_matrix)
    
    print(f"\nOrientation (Quaternion):")
    print(f"  x: {quat[0]:.4f}")
    print(f"  y: {quat[1]:.4f}")
    print(f"  z: {quat[2]:.4f}")
    print(f"  w: {quat[3]:.4f}")
    
    # Create the pose message
    pose = Pose()
    pose.position = Point(x=entry[0], y=entry[1], z=entry[2])
    pose.orientation = Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])
    
    print("\n" + "="*60)
    print("POSE CALCULATION COMPLETE")
    print("="*60 + "\n")
    
    return pose, insertion_depth

def main():
    # Initialize ROS node
    rospy.init_node('needle_pose_calculator', anonymous=True)
    
    print("\n" + "#"*60)
    print("# SURGICAL ROBOT - NEEDLE POSE CALCULATOR")
    print("#"*60)
    
    # Define test points
    # Sphere: center at (0.5, 0, 0.6), radius 0.10m
    entry_point = [0.45, 0.05, 0.65]   # On sphere surface
    target_point = [0.48, 0.03, 0.62]  # Inside sphere (tumor)
    
    # Calculate the required pose
    needle_pose, depth = calculate_needle_pose(entry_point, target_point)
    
    print("\nRESULT:")
    print(f"  The needle tip must be positioned at: ({needle_pose.position.x:.3f}, {needle_pose.position.y:.3f}, {needle_pose.position.z:.3f})")
    print(f"  With orientation (quaternion): ({needle_pose.orientation.x:.3f}, {needle_pose.orientation.y:.3f}, {needle_pose.orientation.z:.3f}, {needle_pose.orientation.w:.3f})")
    print(f"  Required needle extension: {depth*1000:.1f} mm")
    
    print("\nNext step: Use MoveIt IK to find joint angles for this pose")
    print("="*60 + "\n")

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass