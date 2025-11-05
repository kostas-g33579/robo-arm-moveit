#!/usr/bin/env python3
import sys
import rospy
import moveit_commander

def main():
    rospy.init_node('check_config', anonymous=True)
    moveit_commander.roscpp_initialize(sys.argv)
    
    robot = moveit_commander.RobotCommander()
    
    print("\n" + "="*70)
    print("MOVEIT CONFIGURATION CHECK")
    print("="*70)
    
    print(f"\nPlanning Groups: {robot.get_group_names()}")
    
    for group_name in robot.get_group_names():
        print(f"\n--- Group: {group_name} ---")
        try:
            group = moveit_commander.MoveGroupCommander(group_name)
            print(f"  Active joints: {group.get_active_joints()}")
            print(f"  End effector: {group.get_end_effector_link()}")
            print(f"  Planning frame: {group.get_planning_frame()}")
        except Exception as e:
            print(f"  ERROR loading group: {e}")
    
    moveit_commander.roscpp_shutdown()

if __name__ == '__main__':
    try:
        main()
    except Exception as e:
        print(f"ERROR: {e}")