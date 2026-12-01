#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
启动时向 /initialpose 话题下发一次初始位姿。

多机器人导航时每台机器人从不同位置启动，如果都默认从 (0,0,0) 开始，
AMCL 会在错误的位姿上收敛。这里在 bringup 时显式下发各自的真实初始位姿。

用法(通常由 launch 调用)：
    rosrun turn_on_wheeltec_robot pub_initial_pose.py _x:=1.5 _y:=-0.3 _yaw:=1.57 _frame_id:=map
"""
import rospy
import math

from geometry_msgs.msg import PoseWithCovarianceStamped


def main():
    rospy.init_node('pub_initial_pose', anonymous=True, disable_signals=True)

    x = rospy.get_param('~x', 0.0)
    y = rospy.get_param('~y', 0.0)
    yaw = rospy.get_param('~yaw', 0.0)
    frame_id = rospy.get_param('~frame_id', 'map')

    # 等一下 amcl 起来，否则 initialpose 会被丢掉
    rospy.sleep(rospy.get_param('~delay', 3.0))

    msg = PoseWithCovarianceStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = frame_id
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = 0.0
    msg.pose.pose.orientation.x = 0.0
    msg.pose.pose.orientation.y = 0.0
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

    # 位置协方差：给一个中等初值，交给 AMCL 收敛
    msg.pose.covariance[0] = 0.25
    msg.pose.covariance[7] = 0.25
    msg.pose.covariance[35] = 0.068

    pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1, latch=True)
    # 多等一下让订阅者完成连接(latch 会保留最后一条)
    for _ in range(20):
        if pub.get_num_connections() > 0:
            break
        rospy.sleep(0.1)

    pub.publish(msg)
    rospy.sleep(0.5)
    rospy.loginfo('initial pose sent: frame=%s x=%.3f y=%.3f yaw=%.3f', frame_id, x, y, yaw)


if __name__ == '__main__':
    main()
