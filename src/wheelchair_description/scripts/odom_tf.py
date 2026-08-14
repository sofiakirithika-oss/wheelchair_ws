#!/usr/bin/env python3
import rospy, tf2_ros
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
rospy.init_node("odom_tf")
br=tf2_ros.TransformBroadcaster(); last=[rospy.Time(0)]
def cb(m):
    now=rospy.Time.now()
    if now<=last[0]: return
    last[0]=now
    t=TransformStamped()
    t.header.stamp=now; t.header.frame_id="odom"; t.child_frame_id="base_footprint"
    t.transform.translation.x=m.pose.pose.position.x
    t.transform.translation.y=m.pose.pose.position.y
    t.transform.translation.z=0.0
    t.transform.rotation=m.pose.pose.orientation
    br.sendTransform(t)
rospy.Subscriber("/odom", Odometry, cb); rospy.spin()
