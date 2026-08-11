#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist, TwistStamped

def cb(msg):
    pub.publish(msg.twist)

if __name__ == '__main__':
    rospy.init_node('twist_stamped_converter')
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    rospy.Subscriber('/cmd_vel_stamped', TwistStamped, cb)
    rospy.spin()
