#!/usr/bin/env python3 

import rospy 
from sensor_msgs.msg import Range 
from geometry_msgs.msg import Twist 

STOP_DISTANCE = 0.25 

distances = { "side_left": 99.0, "side_right": 99.0, "rear_left":99.0, "rear_right": 99.0, } 

stop_pub = None 

def sensor_callback(msg, sensor_name): 
	distances[sensor_name] = msg.range
	check_safety()  

def check_safety():
    closest = min(distances.values())
    if closest < STOP_DISTANCE:
        stop_pub.publish(Twist())   # publish a zero-velocity command = STOP
        rospy.logwarn(f"BLIND-SPOT OBSTACLE at {closest:.2f} m - STOPPING")

if __name__ == "__main__":
    rospy.init_node("safety_node")
    stop_pub = rospy.Publisher("/safety/cmd_vel", Twist, queue_size=1)

    for name in distances.keys():
        topic = "/tof/" + name
        rospy.Subscriber(topic, Range, sensor_callback, callback_args=name)

    rospy.loginfo("Safety node running - monitoring 4 ToF sensors")
    rospy.spin() 
