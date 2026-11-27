#!/usr/bin/env python
"""Bridge autonomous Twist velocity to the worm chassis Command message."""

import math
import time

import rospy
from geometry_msgs.msg import Twist
from wheeltec_robot_rc.msg import Command


class NavTwistBridge(object):
    def __init__(self):
        self.enabled_param = rospy.get_name() + "/enabled"
        self.timeout = float(rospy.get_param("~command_timeout", 0.5))
        self.max_x = float(rospy.get_param("~max_linear_x", 0.25))
        self.max_y = float(rospy.get_param("~max_linear_y", 0.25))
        self.max_w = float(rospy.get_param("~max_angular_z", 0.7))
        self.last_rx = 0.0
        self.active = False
        output = rospy.get_param("~command_topic", "/robot_1/cmd_vel")
        input_topic = rospy.get_param("~twist_topic", "/robot_1/nav_cmd_vel")
        self.publisher = rospy.Publisher(output, Command, queue_size=10)
        rospy.Subscriber(input_topic, Twist, self.on_twist, queue_size=10)
        rospy.Timer(rospy.Duration(0.1), self.on_timer)
        rospy.on_shutdown(self.stop)
        rospy.loginfo("nav_twist_bridge: %s -> %s; enabled param %s starts false", input_topic, output, self.enabled_param)

    @staticmethod
    def bounded(value, limit):
        if math.isnan(value) or math.isinf(value):
            raise ValueError("non-finite velocity")
        return max(-limit, min(limit, value))

    def publish_motion(self, twist):
        command = Command()
        command.motion = twist
        command.lift = 0
        command.stretch = 0
        command.combine = 0
        self.publisher.publish(command)

    def on_twist(self, message):
        if not rospy.get_param(self.enabled_param, False):
            return
        try:
            motion = Twist()
            motion.linear.x = self.bounded(message.linear.x, self.max_x)
            motion.linear.y = self.bounded(message.linear.y, self.max_y)
            motion.angular.z = self.bounded(message.angular.z, self.max_w)
        except ValueError as exc:
            rospy.logwarn_throttle(2.0, "nav_twist_bridge: %s", str(exc))
            self.stop()
            return
        self.publish_motion(motion)
        self.last_rx = time.time()
        self.active = True

    def on_timer(self, _event):
        if not self.active:
            return
        if not rospy.get_param(self.enabled_param, False) or time.time() - self.last_rx > self.timeout:
            self.stop()

    def stop(self):
        if self.active:
            self.publish_motion(Twist())
            self.active = False


if __name__ == "__main__":
    rospy.init_node("nav_twist_bridge")
    NavTwistBridge()
    rospy.spin()
