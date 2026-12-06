#!/usr/bin/env python
# Wait for the mapping TF before starting gmapping, preserving driver settings.
import os
import sys
import time
import rospy
import tf
from sensor_msgs.msg import LaserScan

if len(sys.argv) < 4:
    raise SystemExit('Expected odom_frame scan_topic executable [args...]')
target, topic = sys.argv[1:3]
command = sys.argv[3:]
rospy.init_node('wait_mapping_tf', argv=[sys.argv[0]], anonymous=True)
listener = tf.TransformListener()
deadline = time.time()+30
while not rospy.is_shutdown() and time.time() < deadline:
    try:
        scan = rospy.wait_for_message(topic, LaserScan, timeout=2)
        listener.waitForTransform(target, scan.header.frame_id, scan.header.stamp, rospy.Duration(2))
        rospy.loginfo('Mapping TF ready; starting gmapping')
        rospy.signal_shutdown('Starting gmapping')
        os.execv(command[0], command)
    except (rospy.ROSException, tf.Exception) as exc:
        rospy.logwarn('Waiting for mapping TF: %s', exc)
raise SystemExit('Mapping TF not ready after 30 seconds; check scan/EKF')
