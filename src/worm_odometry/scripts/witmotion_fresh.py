#!/usr/bin/env python
"""Publish only newly decoded gyro frames; never stamp cached gyro as new."""
import collections
import json
import math
import time
import serial
import rospy
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger, TriggerResponse
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from worm_odometry.witmotion import Parser, decode, monotonic

clock = monotonic


class Driver(object):
    def __init__(self):
        self.port = rospy.get_param('~serial_port', '/dev/witmotion_imu')
        self.baud = int(rospy.get_param('~baud_rate', 115200))
        self.frame = rospy.get_param('~frame_id', 'gyro_link')
        self.parser = Parser()
        self.fd = None
        self.retry_at = 0.
        self.last = {}
        self.values = {}
        self.bias = [float(v) for v in rospy.get_param('~gyro_bias_xyz', [0., 0., 0.])]
        self.auto_bias = bool(rospy.get_param('~auto_bias', True))
        self.bias_window = float(rospy.get_param('~bias_window_s', 5.0))
        self.bias_max_std = float(rospy.get_param('~bias_max_std', .02))
        self.ready = not self.auto_bias
        self.samples = collections.deque()
        self.reset_requested = False
        self.odom_rx = 0.
        self.stopped = False
        self.started = clock()
        self.gyro_variance = float(rospy.get_param('~gyro_variance', .0004))
        self.cache_age = float(rospy.get_param('~auxiliary_max_age', .25))
        self.pub = rospy.Publisher('imu', Imu, queue_size=1, tcp_nodelay=True)
        self.raw_pub = rospy.Publisher('imu_raw', Imu, queue_size=1, tcp_nodelay=True)
        self.diag = rospy.Publisher('/diagnostics', DiagnosticArray, queue_size=2)
        self.odom_sub = rospy.Subscriber('odom', Odometry, self.on_odom, queue_size=1, tcp_nodelay=True)
        rospy.Service('~reset_gyro_bias', Trigger, self.reset_bias)
        self.next_diag = 0.
        rospy.on_shutdown(self.close)

    def on_odom(self, msg):
        v = msg.twist.twist
        self.stopped = math.hypot(v.linear.x, v.linear.y) < .01 and abs(v.angular.z) < .02
        self.odom_rx = clock()

    def reset_bias(self, _request):
        # Service only schedules a new stationary calibration, never blocks UART.
        self.reset_requested = True
        return TriggerResponse(success=True, message='Awaiting stationary wheel odometry and fresh gyro bias window')

    def close(self):
        if self.fd:
            self.fd.close()
            self.fd = None

    def open(self):
        self.fd = serial.Serial(self.port, self.baud, timeout=.02, write_timeout=.1,
                                xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True)
        # pyserial configures raw, binary-safe termios (including IXON/ICRNL off).
        self.fd.reset_input_buffer()
        self.parser.buffer = bytearray()
        self.last.clear()
        self.values.clear()
        self.samples.clear()
        self.ready = not self.auto_bias
        rospy.loginfo('Fresh WitMotion opened %s; publish trigger=0x52, raw UART', self.port)

    def handle(self, kind, raw):
        now = clock()
        value = decode(kind, raw)
        if value is None:
            return
        self.values[kind], self.last[kind] = value, now
        if kind != 0x52:
            return
        raw_msg = Imu()
        raw_msg.header.stamp = rospy.Time.now()
        raw_msg.header.frame_id = self.frame
        raw_msg.orientation_covariance[0] = -1.
        raw_msg.linear_acceleration_covariance[0] = -1.
        raw_msg.angular_velocity.x, raw_msg.angular_velocity.y, raw_msg.angular_velocity.z = value
        for j in (0, 4, 8):
            raw_msg.angular_velocity_covariance[j] = self.gyro_variance
        self.raw_pub.publish(raw_msg)
        if self.reset_requested:
            self.reset_requested = False
            self.ready = False
            self.samples.clear()
        if not self.ready:
            # Do not learn a turn as bias. A moving wheel stream, stale odom,
            # excessive gyro mean/noise, or gyro packet gap restarts calibration.
            if (not self.stopped or now-self.odom_rx > .25 or max(abs(v) for v in value) > .05 or
                    (self.samples and now-self.samples[-1][0] > .25)):
                self.samples.clear()
                return
            self.samples.append((now, list(value)))
            while self.samples and now-self.samples[0][0] > self.bias_window+.5:
                self.samples.popleft()
            if len(self.samples) < max(20, int(self.bias_window*8)) or now-self.samples[0][0] < self.bias_window:
                return
            mean = [sum(s[1][j] for s in self.samples)/len(self.samples) for j in range(3)]
            std = [math.sqrt(sum((s[1][j]-mean[j])**2 for s in self.samples)/len(self.samples)) for j in range(3)]
            if max(std) > self.bias_max_std:
                self.samples.clear()
                return
            self.bias, self.ready = mean, True
            rospy.set_param('~estimated_gyro_bias_xyz', self.bias)
            rospy.set_param('~stationary_gyro_std_xyz', std)
            rospy.loginfo('Stationary gyro bias calibrated: %s rad/s', self.bias)
        msg = Imu()
        msg.header.stamp = raw_msg.header.stamp
        msg.header.frame_id = self.frame
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = [value[j]-self.bias[j] for j in range(3)]
        for j in (0, 4, 8):
            msg.angular_velocity_covariance[j] = self.gyro_variance
        # Legacy comparison only: these optional fields have independent ages.
        if 0x53 in self.last and now-self.last[0x53] <= self.cache_age:
            q = self.values[0x53]
            msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = q
            msg.orientation_covariance = [1e6, 0, 0, 0, 1e6, 0, 0, 0, .04]
        else:
            msg.orientation.w = 1.
            msg.orientation_covariance[0] = -1.
        if 0x51 in self.last and now-self.last[0x51] <= self.cache_age:
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = self.values[0x51]
            for j in (0, 4, 8):
                msg.linear_acceleration_covariance[j] = .1
        else:
            msg.linear_acceleration_covariance[0] = -1.
        self.pub.publish(msg)

    def diagnostics(self):
        now = clock()
        status = DiagnosticStatus()
        status.name = rospy.get_name()+'/serial_gyro'
        status.hardware_id = self.port
        age = now-self.last.get(0x52, self.started)
        status.level = DiagnosticStatus.OK if self.fd and self.ready and age < .25 else DiagnosticStatus.WARN
        status.message = 'fresh gyro' if status.level == 0 else 'waiting for fresh gyro / stationary bias calibration'
        values = {'port_open': bool(self.fd), 'bias_ready': self.ready, 'gyro_bias_xyz': self.bias,
                  'raw_gyro_xyz_rad_s': self.values.get(0x52),
                  'stationary_window_samples': len(self.samples),
                  'wheel_stopped': self.stopped, 'wheel_age_s': now-self.odom_rx,
                  'gyro_age_s': age, 'checksum_errors': self.parser.checksum_errors,
                  'discarded_bytes': self.parser.discarded_bytes,
                  'valid_accel_frames': self.parser.counts.get(0x51, 0),
                  'valid_gyro_frames': self.parser.counts.get(0x52, 0),
                  'valid_angle_frames': self.parser.counts.get(0x53, 0)}
        for kind, name in [(0x51, 'accel_age_s'), (0x53, 'angle_age_s')]:
            values[name] = now-self.last[kind] if kind in self.last else 'not_received'
        status.values = [KeyValue(key=str(k), value=json.dumps(v)) for k, v in sorted(values.items())]
        out = DiagnosticArray();out.header.stamp = rospy.Time.now();out.status = [status]
        self.diag.publish(out)

    def run(self):
        while not rospy.is_shutdown():
            try:
                if not self.fd and clock() >= self.retry_at:
                    self.open()
                if self.fd:
                    if self.fd.in_waiting > 512:
                        # No device timestamp is available. Discard a stale UART
                        # backlog rather than publishing it with fresh ROS times.
                        self.fd.reset_input_buffer()
                        self.parser.buffer = bytearray()
                        rospy.logwarn_throttle(2., 'Discarded stale IMU UART backlog')
                    data = self.fd.read(max(1, min(self.fd.in_waiting, 512)))
                    frames = self.parser.feed(data)
                    last_gyro = None
                    for kind, raw in frames:
                        if kind == 0x52:
                            last_gyro = raw
                        else:
                            self.handle(kind, raw)
                    if last_gyro is not None:
                        self.handle(0x52, last_gyro)
                else:
                    rospy.rostime.wallsleep(.05)
            except (serial.SerialException, OSError, IOError) as exc:
                rospy.logerr_throttle(2., 'WitMotion serial failure: %s', str(exc))
                self.close()
                self.retry_at = clock()+1.
            if clock() >= self.next_diag:
                self.diagnostics()
                self.next_diag = clock()+1.


if __name__ == '__main__':
    rospy.init_node('witmotion_imu')
    Driver().run()
