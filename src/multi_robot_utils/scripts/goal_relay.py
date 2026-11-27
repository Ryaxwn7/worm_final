#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
goal_relay.py —— 多机器人人工目标点转发

解决什么问题
------------
多机导航时，RViz 的 "2D Nav Goal" 工具只会往一个固定话题发布目标。
如果直接用它，点一次只能发给一台机器人；而且 RViz 里也不好切换是哪一台。

本节点的用法
------------
1. 在 RViz 里把 "2D Nav Goal" 的 Topic 改成 /goal_command （全局，任意机器人共享）。
2. 选好目标点后，在话题工具里选择目标机器人：
   rostopic pub /goal_target std_msgs/String "robot_2"
   （latched 话题，只发一次即可，之后 RViz 里连续点都发给 robot_2）
3. 需要换机器人时再发一次 /goal_target 即可。
4. 随时可以清空目标： rostopic pub /goal_target std_msgs/String ""

节点会把收到的目标转换到全局 map 坐标系后，转发给 /<robot>/move_base_simple_goal。

另外还提供一个 ~/auto_repeat 参数：开启后收到一个目标会自动按 keep_rate 重复下发，
用于对抗 move_base 偶发丢目标的情况（默认关闭）。

参数
----
  ~robot_names   list<string>  机器人名字列表
  ~world_frame   string        全局地图坐标系，默认 map
  ~listen_topic  string        RViz 目标点输入话题，默认 /goal_command
  ~target_topic  string        机器人选择话题(std_msgs/String)，默认 /goal_target
  ~timeout       double        目标超时秒数，超过后自动置为「无机器人」，默认 0(不超时)
  ~auto_repeat   bool          是否自动重复下发，默认 false
  ~keep_rate     double        auto_repeat 时的重复频率 Hz，默认 1.0
"""

import threading

import rospy

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import tf2_ros


class GoalRelay(object):
    def __init__(self):
        self.world_frame = rospy.get_param('~world_frame', 'map')
        self.listen_topic = rospy.get_param('~listen_topic', '/goal_command')
        self.target_topic = rospy.get_param('~target_topic', '/goal_target')
        self.timeout = rospy.get_param('~timeout', 0.0)
        self.auto_repeat = rospy.get_param('~auto_repeat', False)
        self.keep_rate = rospy.get_param('~keep_rate', 1.0)

        raw = rospy.get_param('~robot_names', [])
        if isinstance(raw, str):
            raw = [raw]
        self.robot_names = [str(r) for r in raw]
        if not self.robot_names:
            raise rospy.ROSInitException('必须通过 ~robot_names 指定机器人列表')

        self._lock = threading.Lock()
        self.target = ''
        self.goal = None            # PoseStamped，全局系
        self.goal_time = 0.0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.pubs = dict((n, rospy.Publisher('/%s/move_base_simple_goal' % n,
                                             PoseStamped, queue_size=1))
                         for n in self.robot_names)

        # latched：RViz 端连上来立刻能拿到当前选中的机器人
        rospy.Subscriber(self.target_topic, String, self._cb_target, queue_size=1)
        rospy.Subscriber(self.listen_topic, PoseStamped, self._cb_goal, queue_size=1)

        # 反向接口：直接按机器人名下发，便于脚本或 rosbag 回放
        self.cmd_pub = rospy.Publisher('/goal_for_robot', String, queue_size=5)

        rospy.loginfo('goal_relay 启动: robots=%s listen=%s target=%s',
                      self.robot_names, self.listen_topic, self.target_topic)

        if self.auto_repeat:
            rate = rospy.Rate(max(self.keep_rate, 0.1))
            while not rospy.is_shutdown():
                try:
                    self._resend()
                    rate.sleep()
                except rospy.ROSInterruptException:
                    break
                except Exception as e:
                    rospy.logwarn_throttle(5.0, 'goal_relay 异常: %s' % e)

    # ------------------------------------------------------------------
    def _cb_target(self, msg):
        name = (msg.data or '').strip()
        with self._lock:
            if name and name not in self.pubs:
                rospy.logwarn('未知机器人 "%s"，可选: %s', name, self.robot_names)
                return
            self.target = name
        rospy.loginfo('目标机器人切换为: %s', name if name else '(无)')

    def _cb_goal(self, msg):
        with self._lock:
            self.goal = msg
            self.goal_time = rospy.Time.now().to_sec()

    # ------------------------------------------------------------------
    def _to_world(self, pose):
        """把 RViz 发来的目标转换到全局地图坐标系。"""
        frame = pose.header.frame_id or self.world_frame
        if not frame or frame == self.world_frame:
            return pose
        try:
            tf = self.tf_buffer.lookup_transform(
                self.world_frame, frame,
                pose.header.stamp if pose.header.stamp else rospy.Time(0),
                rospy.Duration(0.5))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as e:
            rospy.logwarn_throttle(3.0, '目标点从 %s -> %s 转换失败: %s',
                                   frame, self.world_frame, e)
            return None
        from tf2_geometry_msgs import do_transform_pose
        import copy
        out = copy.deepcopy(pose)
        out.header.frame_id = self.world_frame
        return do_transform_pose(pose, tf.transform)

    # ------------------------------------------------------------------
    def _resend(self):
        now = rospy.Time.now().to_sec()
        with self._lock:
            target = self.target
            goal = self.goal
            t0 = self.goal_time
        if not target or goal is None:
            return
        if self.timeout > 0 and (now - t0) > self.timeout:
            with self._lock:
                self.goal = None
            return
        out = self._to_world(goal)
        if out is None:
            return
        out.header.stamp = rospy.Time.now()
        self.pubs[target].publish(out)
        rospy.loginfo_throttle(10.0, '目标已转发 -> %s (%.2f, %.2f)',
                               target, out.pose.position.x, out.pose.position.y)

    # ------------------------------------------------------------------
    def spin(self):
        rospy.spin()


def main():
    rospy.init_node('goal_relay')
    node = GoalRelay()
    if not node.auto_repeat:
        node.spin()


if __name__ == '__main__':
    main()
