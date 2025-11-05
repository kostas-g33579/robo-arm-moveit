#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
import numpy as np
from geometry_msgs.msg import Pose, Point, Quaternion

def test_simple_reach():
    """Test if robot can reach a point without any constraints."""
    rospy.init_node('test_reachability', anonymous=True)
    moveit_commander.roscpp_initialize(sys.argv)
    
    robot = moveit_commander.RobotCommander()
    move_group = moveit_commander.MoveGroupCommander('full_robot')
    
    print("\n" + "="*70)
    print("REACHABILITY TEST")
    print("="*70)
    
    # Test different positions
    test_points = [
        ([0.95, 0.05, 0.65], "Entry point (10cm before sphere)"),
        ([0.85, 0.05, 0.65], "20cm before sphere"),
        ([0.75, 0.05, 0.65], "30cm before sphere"),
        ([0.95, 0.00, 0.65], "Entry point centered (y=0)"),
    ]
    
    for pos, description in test_points:
        print(f"\nTesting: {description}")
        print(f"Position: {pos}")
        
        # Simple pose - just position, no specific orientation
        pose = Pose()
        pose.position.x = pos[0]
        pose.position.y = pos[1]
        pose.position.z = pos[2]
        pose.orientation.w = 1.0  # Neutral orientation
        
        move_group.set_pose_target(pose)
        move_group.set_planning_time(5.0)
        
        try:
            plan = move_group.plan()
            if isinstance(plan, tuple):
                success = plan[0]
            else:
                success = plan is not None
            
            if success:
                print(f"  ✓ REACHABLE")
            else:
                print(f"  ✗ NOT REACHABLE")
        except Exception as e:
            print(f"  ✗ ERROR: {e}")
        
        move_group.clear_pose_targets()
    
    print("\n" + "="*70)
    moveit_commander.roscpp_shutdown()

if __name__ == '__main__':
    try:
        test_simple_reach()
    except Exception as e:
        print(f"ERROR: {e}")
        import traceback
        traceback.print_exc()