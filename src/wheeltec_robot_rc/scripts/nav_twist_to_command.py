#!/usr/bin/env python
"""Forward the latest navigation velocity without synchronous master calls."""

import math
import threading
import time
import os

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from wheeltec_robot_rc.msg import Command

# Python 2 on Melodic may not expose monotonic; timeout never uses ROS sim time.
wall_clock = getattr(time, "monotonic", lambda: os.times()[4])


class NavTwistBridge(object):
    def __init__(self):
        self.enabled_param = rospy.get_name() + "/enabled"
        self.timeout = float(rospy.get_param("~command_timeout", 0.5))
        self.max_x = float(rospy.get_param("~max_linear_x", 0.25))
        self.max_y = float(rospy.get_param("~max_linear_y", 0.25))
        self.max_w = float(rospy.get_param("~max_angular_z", 0.7))
        if self.timeout <= 0:
            raise ValueError("command_timeout must be positive")
        self.lock = threading.RLock()
        self.last_rx = 0.0
        self.active = False
        self.readiness_param = rospy.get_name().rsplit('/', 1)[0]+'/require_odometry_ready'
        self.require_ready = bool(rospy.get_param('~require_odometry_ready', False) or
                                  rospy.get_param_cached(self.readiness_param, False))
        self.ready = False
        self.ready_rx = 0.0
        # Subscribe to parameter updates once, before accepting velocities. ROS
        # pushes later changes into this cache; the motion path never does RPC.
        self.enabled = bool(rospy.get_param_cached(self.enabled_param, False))
        output = rospy.get_param("~command_topic", "/robot_1/cmd_vel")
        input_topic = rospy.get_param("~twist_topic", "/robot_1/nav_cmd_vel")
        self.publisher = rospy.Publisher(output, Command, queue_size=1, tcp_nodelay=True)
        self.subscriber = rospy.Subscriber(input_topic, Twist, self.on_twist,
                                           queue_size=1, tcp_nodelay=True)
        # Subscribe even when the fusion launch has not yet set its parameter.
        # Otherwise a late requirement would latch on without a health input.
        self.health_subscriber = rospy.Subscriber('odometry_ready', Bool, self.on_health,
                                                  queue_size=1, tcp_nodelay=True)
        # Separate threads: a cache refresh must never hold up the watchdog.
        self.enabled_timer = rospy.Timer(rospy.Duration(0.05), self.refresh_enabled)
        self.watchdog_timer = rospy.Timer(rospy.Duration(0.05), self.on_timer)
        rospy.on_shutdown(self.stop)
        rospy.loginfo("nav_twist_bridge: %s -> %s; cached switch %s=%s, latest-command queues",
                      input_topic, output, self.enabled_param, self.enabled)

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

    def refresh_enabled(self, _event):
        # Keep even a possible cache miss / resubscription outside the lock and
        # outside the velocity and watchdog callbacks.
        try:
            enabled = bool(rospy.get_param_cached(self.enabled_param, False))
            require_ready = bool(rospy.get_param_cached(self.readiness_param, False))
        except Exception as exc:
            enabled = False
            require_ready = self.require_ready
            rospy.logwarn_throttle(2.0, "nav_twist_bridge: switch unavailable: %s", str(exc))
        with self.lock:
            # Latch this on: startup order and later parameter deletion must
            # never silently bypass a required gyro/fusion health interlock.
            self.require_ready = self.require_ready or require_ready
            self.enabled = enabled
            if not enabled or not self.healthy():
                self.stop()

    def on_twist(self, message):
        received = wall_clock()
        with self.lock:
            if not self.enabled or not self.healthy():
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
            if wall_clock() - received > self.timeout:
                self.stop()
                return
            self.publish_motion(motion)
            self.last_rx = received
            self.active = True

    def on_timer(self, _event):
        with self.lock:
            if self.active and (not self.enabled or not self.healthy() or wall_clock() - self.last_rx > self.timeout):
                self.stop()

    def healthy(self):
        return not self.require_ready or (self.ready and wall_clock()-self.ready_rx < .35)

    def on_health(self, message):
        with self.lock:
            self.ready, self.ready_rx = message.data, wall_clock()
            if self.require_ready and not self.ready:
                self.stop()

    def stop(self):
        with self.lock:
            if self.active:
                self.publish_motion(Twist())
                self.active = False


if __name__ == "__main__":
    rospy.init_node("nav_twist_bridge")
    NavTwistBridge()
    rospy.spin()
