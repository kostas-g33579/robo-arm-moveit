#!/usr/bin/env python3
import rospy
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

def publish_markers():
    rospy.init_node('target_visualizer')
    marker_pub = rospy.Publisher('/visualization_marker', Marker, queue_size=10)
    
    rospy.sleep(1)  # Wait for publisher to be ready
    
    # Sphere (patient head)
    sphere = Marker()
    sphere.header.frame_id = "world"
    sphere.header.stamp = rospy.Time.now()
    sphere.ns = "patient"
    sphere.id = 0
    sphere.type = Marker.SPHERE
    sphere.action = Marker.ADD
    sphere.pose.position.x = 1.1
    sphere.pose.position.y = 0.0
    sphere.pose.position.z = 0.6
    sphere.pose.orientation.w = 1.0
    sphere.scale.x = 0.20  # diameter = 2 * radius
    sphere.scale.y = 0.20
    sphere.scale.z = 0.20
    sphere.color.r = 1.0
    sphere.color.g = 0.8
    sphere.color.b = 0.8
    sphere.color.a = 0.5
    
    # Entry point
    entry = Marker()
    entry.header.frame_id = "world"
    entry.header.stamp = rospy.Time.now()
    entry.ns = "target"
    entry.id = 1
    entry.type = Marker.SPHERE
    entry.action = Marker.ADD
    entry.pose.position.x = 0.95
    entry.pose.position.y = 0.05
    entry.pose.position.z = 0.65
    entry.pose.orientation.w = 1.0
    entry.scale.x = 0.02
    entry.scale.y = 0.02
    entry.scale.z = 0.02
    entry.color.r = 0.0
    entry.color.g = 1.0
    entry.color.b = 0.0
    entry.color.a = 1.0
    
    # Target point
    target = Marker()
    target.header.frame_id = "world"
    target.header.stamp = rospy.Time.now()
    target.ns = "target"
    target.id = 2
    target.type = Marker.SPHERE
    target.action = Marker.ADD
    target.pose.position.x = 1.08
    target.pose.position.y = 0.03
    target.pose.position.z = 0.62
    target.pose.orientation.w = 1.0
    target.scale.x = 0.02
    target.scale.y = 0.02
    target.scale.z = 0.02
    target.color.r = 1.0
    target.color.g = 0.0
    target.color.b = 0.0
    target.color.a = 1.0
    
    # Line from entry to target
    line = Marker()
    line.header.frame_id = "world"
    line.header.stamp = rospy.Time.now()
    line.ns = "target"
    line.id = 3
    line.type = Marker.LINE_STRIP
    line.action = Marker.ADD
    line.scale.x = 0.003
    line.color.r = 1.0
    line.color.g = 1.0
    line.color.b = 0.0
    line.color.a = 1.0
    line.points.append(Point(0.95, 0.05, 0.65))
    line.points.append(Point(1.08, 0.03, 0.62))
    
    rate = rospy.Rate(1)
    print("Publishing markers... Check RViz")
    print("Sphere (head): center at (1.1, 0, 0.6), radius 0.1m")
    print("Entry point (green): (1.05, 0.05, 0.65)")
    print("Target point (red): (1.08, 0.03, 0.62)")
    
    while not rospy.is_shutdown():
        marker_pub.publish(sphere)
        marker_pub.publish(entry)
        marker_pub.publish(target)
        marker_pub.publish(line)
        rate.sleep()

if __name__ == '__main__':
    try:
        publish_markers()
    except rospy.ROSInterruptException:
        pass