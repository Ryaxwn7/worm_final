#!/usr/bin/env python
"""Prepare wheel velocity covariance and preserve the legacy pose interface."""
import copy
import math
import time
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from worm_odometry.witmotion import monotonic

clock = monotonic


def finite(values):
    return all(not math.isnan(v) and not math.isinf(v) for v in values)


class Output(object):
    def __init__(self):
        self.base = rospy.get_param('~base_frame')
        self.vx_var = float(rospy.get_param('~vx_variance', .0004))
        self.vy_var = float(rospy.get_param('~vy_variance', .0016))
        mode = rospy.get_param('~odometry_mode', 'wheel_imu')
        if mode not in ('wheel', 'wheel_imu'):
            raise ValueError('Unknown odometry mode: '+mode)
        self.wheel_only = mode == 'wheel'
        self.wz_var = float(rospy.get_param('~wz_variance', .0025))
        if not finite([self.wz_var]) or self.wz_var <= 0:
            raise ValueError('Invalid wheel yaw rate variance')
        self.last = {'wheel': 0., 'filter': 0.}
        if not self.wheel_only:
            self.last['gyro'] = 0.
        self.wheel = rospy.Publisher('wheel_odom_for_fusion', Odometry, queue_size=1, tcp_nodelay=True)
        self.pose = rospy.Publisher('robot_pose_ekf/odom_combined', PoseWithCovarianceStamped, queue_size=1)
        self.ready = rospy.Publisher('odometry_ready', Bool, queue_size=1, latch=True)
        self.diag = rospy.Publisher('/diagnostics', DiagnosticArray, queue_size=2)
        rospy.Subscriber('odom', Odometry, self.on_wheel, queue_size=1, tcp_nodelay=True)
        if not self.wheel_only:
            rospy.Subscriber('imu', Imu, self.on_imu, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('odometry/filtered', Odometry, self.on_filtered, queue_size=1, tcp_nodelay=True)
        self.ready.publish(Bool(data=False))
        rospy.Timer(rospy.Duration(.1), self.health)

    @staticmethod
    def fresh(msg):
        age = (rospy.Time.now()-msg.header.stamp).to_sec()
        return -.1 <= age <= .3

    def on_wheel(self, msg):
        v = msg.twist.twist
        if (not self.fresh(msg) or msg.child_frame_id.lstrip('/') != self.base.lstrip('/') or
                not finite([v.linear.x, v.linear.y, v.angular.z])):
            return
        self.last['wheel'] = clock()
        output = copy.deepcopy(msg)
        output.pose.pose.position.z = 0.
        output.twist.covariance = [0.]*36
        for j in (14, 21, 28, 35):
            output.twist.covariance[j] = 1e6
        output.twist.covariance[0] = self.vx_var
        output.twist.covariance[7] = self.vy_var*(2. if abs(v.linear.y) > .03 else 1.)
        if self.wheel_only:
            output.twist.covariance[35] = self.wz_var
        self.wheel.publish(output)

    def on_imu(self, msg):
        w = msg.angular_velocity
        if self.fresh(msg) and finite([w.x, w.y, w.z]) and msg.angular_velocity_covariance[0] >= 0:
            self.last['gyro'] = clock()

    def on_filtered(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not self.fresh(msg) or not finite([p.x, p.y, p.z, q.x, q.y, q.z, q.w]):
            return
        self.last['filter'] = clock()
        output = PoseWithCovarianceStamped()
        output.header = msg.header
        output.pose = msg.pose
        self.pose.publish(output)

    def health(self, _event):
        ages = {key: clock()-value for key, value in self.last.items()}
        ready = all(age < .35 for age in ages.values())
        self.ready.publish(Bool(data=ready))
        status = DiagnosticStatus()
        status.name = rospy.get_name()+'/input_freshness'
        status.level = DiagnosticStatus.OK if ready else DiagnosticStatus.WARN
        status.message = ('wheel+filter fresh' if self.wheel_only else 'wheel+gyro+filter fresh') if ready else 'odometry not ready; missing/stale input'
        status.values = [KeyValue(key=key+'_age_s', value=str(value)) for key, value in sorted(ages.items())]
        out = DiagnosticArray();out.header.stamp = rospy.Time.now();out.status = [status]
        self.diag.publish(out)


if __name__ == '__main__':
    rospy.init_node('fusion_output')
    Output()
    rospy.spin()
