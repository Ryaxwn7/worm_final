#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
frontier_explorer.py —— 多机器人 frontier 自主探索分配

思路（刻意保持简单，避免 RRT 的计算与通信开销）
------------------------------------------------
1. 订阅合并后的全局地图 /map。
2. 用 numpy 找出所有 frontier 栅格：未知(-1) 且四邻域中存在已知栅格。
3. 按 cluster_resolution 粗化网格并做连通域聚类（scipy.ndimage.label），
   得到一组候选探索点，每个聚类取质心。
4. 过滤掉离所有机器人都太近（已知区域内部）或太远的点。
5. 贪心分配：对每个 frontier 聚类，找最近的、当前空闲的机器人；
   一台机器人同时只接受一个任务，且同一时刻不重复接受已分配过的点。
6. 给被分配的机器人发布目标点到 /robot_N/move_base_simple_goal。
7. 订阅各机器人 move_base 的 status，判定到达/失败后释放该机器人，
   并把该 frontier 放入黑名单一段时间，避免反复去同一个够不着的点。

相比 rrt_exploration 的好处：没有 RRT 采样、没有 info_radius 内的通信协商，
计算量只跟地图栅格数线性相关，机器人再多也只是多几次距离比较。

参数
----
  ~robot_names        list<string>   机器人名字列表
  ~world_frame        string         全局地图坐标系，默认 map
  ~map_topic          string         地图话题，默认 /map
  ~cluster_resolution double         frontier 聚类粗化分辨率(米)，默认 0.4
  ~min_cluster_size   int            聚类最小栅格数，过滤噪点，默认 4
  ~min_frontier_dist  double         frontier 距机器人最小距离(米)，默认 0.8
  ~max_frontier_dist  double         frontier 距机器人最大距离(米)，默认 15.0
  ~blacklist_time     double         到达后该点被忽略的秒数，默认 30.0
  ~assign_period      double         分配周期(秒)，默认 1.0
  ~publish_markers    bool           是否发布可视化 MarkerArray，默认 true
  ~unknown_thresh     int            判定为未知的栅格值阈值(<=)，默认 -1
  ~occ_thresh         int            判定为障碍的栅格值阈值(>=)，默认 65
"""

import math
import threading

import numpy as np
import rospy

from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from visualization_msgs.msg import Marker, MarkerArray

try:
    from scipy import ndimage
    _HAVE_SCIPY = True
except ImportError:
    _HAVE_SCIPY = False

UNKNOWN = -1
FREE = 0
OCCUPIED = 100

# GoalStatus 常量
PENDING, ACTIVE, PREEMPTED, SUCCEEDED, ABORTED, REJECTED = range(6)


class FrontierExplorer(object):
    def __init__(self):
        self.world_frame = rospy.get_param('~world_frame', 'map')
        self.map_topic = rospy.get_param('~map_topic', '/map')
        self.cluster_res = rospy.get_param('~cluster_resolution', 0.4)
        self.min_cluster_size = rospy.get_param('~min_cluster_size', 4)
        self.min_frontier_dist = rospy.get_param('~min_frontier_dist', 0.8)
        self.max_frontier_dist = rospy.get_param('~max_frontier_dist', 15.0)
        self.blacklist_time = rospy.get_param('~blacklist_time', 30.0)
        self.assign_period = rospy.get_param('~assign_period', 1.0)
        self.publish_markers = rospy.get_param('~publish_markers', True)
        self.unknown_thresh = rospy.get_param('~unknown_thresh', -1)
        self.occ_thresh = rospy.get_param('~occ_thresh', 65)

        raw = rospy.get_param('~robot_names', [])
        if isinstance(raw, str):
            raw = [raw]
        self.robot_names = [str(r) for r in raw]
        if not self.robot_names:
            raise rospy.ROSInitException('必须通过 ~robot_names 指定机器人列表')

        self._lock = threading.Lock()
        self.map_msg = None
        self.map_arr = None

        # robot -> dict(busy, goal, pose, status)
        self.bots = dict(
            (n, {'busy': False, 'goal': None, 'pose': None,
                 'status': PENDING, 'goal_time': 0.0})
            for n in self.robot_names)

        # robot -> 最近一次目标时间戳，用于超时释放
        self.goal_pub = {}
        self.status_sub = []
        self.pose_sub = []
        for name in self.robot_names:
            self.goal_pub[name] = rospy.Publisher(
                '/%s/move_base_simple_goal' % name, PoseStamped, queue_size=1)
            self.status_sub.append(rospy.Subscriber(
                '/%s/move_base/status' % name, GoalStatus,
                self._cb_status, callback_args=name, queue_size=5))
            # 各机器人自己的里程计/AMCL 位姿。用 odom 话题而不是 TF，
            # 通信量小且不依赖额外的 TF 查询。
            self.pose_sub.append(rospy.Subscriber(
                '/%s/amcl_pose' % name, PoseWithCovarianceStamped, self._cb_pose,
                callback_args=name, queue_size=1))
            self.pose_sub.append(rospy.Subscriber(
                '/%s/odom' % name, Odometry, self._cb_pose,
                callback_args=name, queue_size=1))

        rospy.Subscriber(self.map_topic, OccupancyGrid, self._cb_map,
                         queue_size=1, buff_size=2 ** 24)
        self.marker_pub = rospy.Publisher('/frontier_markers', MarkerArray,
                                          queue_size=1, latch=True)

        # frontier 点黑名单: (x, y) -> 过期时间
        self.blacklist = {}

        rospy.loginfo('frontier_explorer 启动: robots=%s frame=%s map=%s scipy=%s',
                      self.robot_names, self.world_frame, self.map_topic, _HAVE_SCIPY)

        rate = rospy.Rate(max(self.assign_period, 0.2))
        while not rospy.is_shutdown():
            try:
                self._tick()
            except Exception as e:
                rospy.logwarn_throttle(5.0, '探索分配异常: %s' % e)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break

    # ------------------------------------------------------------------
    def _cb_map(self, msg):
        with self._lock:
            self.map_msg = msg
            self.map_arr = np.asarray(msg.data, dtype=np.int16)

    def _cb_status(self, msg, name):
        with self._lock:
            self.bots[name]['status'] = msg.status

    def _cb_pose(self, msg, name):
        # geometry_msgs/PoseWithCovarianceStamped (amcl_pose) 或
        # nav_msgs/Odometry (odom)，两者都有 pose.pose
        p = getattr(msg, 'pose', None)
        if p is None:
            return
        pose = getattr(p, 'pose', p)
        with self._lock:
            self.bots[name]['pose'] = (pose.position.x, pose.position.y)

    # ------------------------------------------------------------------
    def _find_frontiers(self, grid):
        """返回候选 frontier 点列表 [(x, y, size), ...]，坐标为全局 map 系。"""
        h = grid.info.height
        w = grid.info.width
        if h < 3 or w < 3:
            return []

        occ = grid.data
        # 已知 = occ 值严格大于 unknown_thresh。
        # gmapping/map_server 用 -1 表示未知、0 表示空闲、>=65 表示障碍，
        # 所以 unknown_thresh 默认 -1 时，已知判定就是 occ > -1（即 occ >= 0）。
        # 注意这里必须是严格大于：若写成 >= -1，未知格也会被当成已知，
        # frontier 将永远为空。
        known = occ > self.unknown_thresh

        # frontier = 未知 且 四邻域至少有一个已知栅格
        neigh_known = np.zeros((h, w), dtype=bool)
        neigh_known[1:, :] |= known[:-1, :]
        neigh_known[:-1, :] |= known[1:, :]
        neigh_known[:, 1:] |= known[:, :-1]
        neigh_known[:, :-1] |= known[:, 1:]
        frontier = (~known) & neigh_known

        if not frontier.any():
            return []

        # 粗化：按 cluster_res 分块，块内有 frontier 就算一块
        cell = max(1, int(round(self.cluster_res / grid.info.resolution)))
        oh = int(math.ceil(h / float(cell)))
        ow = int(math.ceil(w / float(cell)))
        pad_h = oh * cell - h
        pad_w = ow * cell - w
        blocked = np.zeros((h, w), dtype=bool)
        blocked[frontier] = True
        if pad_h or pad_w:
            blocked = np.pad(blocked, ((0, pad_h), (0, pad_w)), mode='constant',
                             constant_values=False)
        coarse = blocked.reshape(oh, cell, ow, cell).any(axis=(1, 3))

        if _HAVE_SCIPY:
            labels, n = ndimage.label(coarse)
            if n == 0:
                return []
            sizes = ndimage.sum(coarse, labels, range(1, n + 1))
            cents = ndimage.center_of_mass(coarse, labels, range(1, n + 1))
        else:
            labels, n, sizes, cents = _label_connected(coarse)
            if n == 0:
                return []

        res = grid.info.resolution
        ox = grid.info.origin.position.x
        oy = grid.info.origin.position.y

        out = []
        for i in range(n):
            if sizes[i] < self.min_cluster_size:
                continue
            # center_of_mass 返回的是粗化栅格中心(行, 列)，换算回世界坐标
            cr, cc = cents[i]
            x = ox + (cc + 0.5) * cell * res
            y = oy + (cr + 0.5) * cell * res
            out.append((x, y, float(sizes[i])))
        return out

    # ------------------------------------------------------------------
    def _tick(self):
        now = rospy.Time.now().to_sec()

        with self._lock:
            grid = self.map_msg
            arr = self.map_arr
            if grid is None or arr is None or \
                    arr.size != grid.info.width * grid.info.height:
                return
            # 更新机器人状态快照
            for n in self.robot_names:
                b = self.bots[n]
                # 超时释放：目标下发太久还没结果，重新分配
                if b['busy'] and (now - b['goal_time']) > self.assign_period * 60:
                    rospy.logwarn_throttle(10.0, '%s 目标超时未完成，重新分配', n)
                    b['busy'] = False
                    b['goal'] = None
                # move_base 报告成功/中止 -> 释放
                if b['busy'] and b['status'] in (SUCCEEDED, ABORTED, REJECTED, PREEMPTED):
                    if b['goal'] is not None:
                        self.blacklist[b['goal']] = now + self.blacklist_time
                    rospy.loginfo('%s 目标结束(%s)，释放', n, b['status'])
                    b['busy'] = False
                    b['goal'] = None

            bot_poses = dict((n, self.bots[n]['pose']) for n in self.robot_names)
            busy = dict((n, self.bots[n]['busy']) for n in self.robot_names)

        if not _HAVE_SCIPY:
            rospy.logwarn_throttle(20.0,
                                   '未安装 scipy，无法做连通域聚类；请 apt install python-scipy')

        # 清理过期黑名单
        with self._lock:
            for k in [k for k, t in self.blacklist.items() if t < now]:
                del self.blacklist[k]

        candidates = self._find_frontiers(grid)
        if self.publish_markers:
            self._publish_markers(grid, candidates, bot_poses)

        # 过滤：距离约束 + 黑名单
        pts = []
        for x, y, size in candidates:
            if self._blacklisted(x, y):
                continue
            dmin = min([math.hypot(x - px, y - py)
                        for px, py in bot_poses.values() if px is not None]
                       or [1e9])
            if dmin < self.min_frontier_dist or dmin > self.max_frontier_dist:
                continue
            pts.append((x, y, size))

        if not pts:
            return

        # 贪心分配：按聚类大小从大到小(信息量大优先)，同层按最近距离
        pts.sort(key=lambda p: -p[2])
        assigned = set()
        for x, y, _size in pts:
            best = None
            best_d = 1e18
            for n in self.robot_names:
                if busy[n]:
                    continue
                px, py = bot_poses.get(n)
                if px is None:
                    continue
                d = math.hypot(x - px, y - py)
                if d < best_d:
                    best_d = d
                    best = n
            if best is None:
                continue
            self._send_goal(best, x, y, now)
            busy[best] = True
            assigned.add((x, y))

    # ------------------------------------------------------------------
    def _blacklisted(self, x, y):
        with self._lock:
            for bx, by in list(self.blacklist):
                if math.hypot(x - bx, y - by) < self.cluster_res:
                    return True
        return False

    # ------------------------------------------------------------------
    def _send_goal(self, name, x, y, now):
        msg = PoseStamped()
        msg.header.frame_id = self.world_frame
        msg.header.stamp = rospy.Time.now()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.w = 1.0
        self.goal_pub[name].publish(msg)
        with self._lock:
            b = self.bots[name]
            b['busy'] = True
            b['goal'] = (x, y)
            b['goal_time'] = now
            b['status'] = ACTIVE
        rospy.loginfo('分配目标: %s -> (%.2f, %.2f)', name, x, y)

    # ------------------------------------------------------------------
    def _publish_markers(self, grid, candidates, bot_poses):
        arr = MarkerArray()
        # frontier 点
        mk = Marker()
        mk.header.frame_id = self.world_frame
        mk.header.stamp = rospy.Time.now()
        mk.ns = 'frontiers'
        mk.id = 0
        mk.type = Marker.SPHERE_LIST
        mk.action = Marker.ADD
        mk.pose.orientation.w = 1.0
        mk.scale.x = 0.12
        mk.scale.y = 0.12
        mk.scale.z = 0.12
        mk.color.r = 0.0
        mk.color.g = 0.8
        mk.color.b = 1.0
        mk.color.a = 0.8
        for x, y, _ in candidates:
            mk.points.append(_pt(x, y, 0.05))
        if not mk.points:
            mk.action = Marker.DELETE
        arr.markers.append(mk)

        # 机器人位置
        mk2 = Marker()
        mk2.header = mk.header
        mk2.ns = 'robots'
        mk2.id = 1
        mk2.type = Marker.SPHERE_LIST
        mk2.action = Marker.ADD
        mk2.pose.orientation.w = 1.0
        mk2.scale.x = 0.3
        mk2.scale.y = 0.3
        mk2.scale.z = 0.3
        mk2.colors = []
        for n in self.robot_names:
            p = bot_poses.get(n)
            if p is None:
                continue
            mk2.points.append(_pt(p[0], p[1], 0.1))
            col = _RGBA(1.0, 0.4, 0.0, 1.0) if self.bots[n]['busy'] else _RGBA(0.2, 1.0, 0.2, 1.0)
            mk2.colors.append(col)
        if not mk2.points:
            mk2.action = Marker.DELETE
        arr.markers.append(mk2)

        self.marker_pub.publish(arr)


# ----------------------------------------------------------------------
def _pt(x, y, z):
    from geometry_msgs.msg import Point
    p = Point()
    p.x = x
    p.y = y
    p.z = z
    return p


def _RGBA(r, g, b, a):
    from std_msgs.msg import ColorRGBA
    c = ColorRGBA()
    c.r, c.g, c.b, c.a = r, g, b, a
    return c


def _label_connected(mask):
    """极简连通域标记（4 邻域），scipy 不可用时的回退实现。
    返回 (labels, n, sizes, centroids)。"""
    h, w = mask.shape
    labels = np.zeros((h, w), dtype=np.int32)
    sizes = []
    cents = []
    cur = 0
    for sy in range(h):
        for sx in range(w):
            if not mask[sy, sx] or labels[sy, sx]:
                continue
            cur += 1
            stack = [(sy, sx)]
            labels[sy, sx] = cur
            pts = []
            while stack:
                y, x = stack.pop()
                pts.append((y, x))
                for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    ny, nx = y + dy, x + dx
                    if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not labels[ny, nx]:
                        labels[ny, nx] = cur
                        stack.append((ny, nx))
            sizes.append(len(pts))
            cents.append((sum(p[0] for p in pts) / float(len(pts)),
                          sum(p[1] for p in pts) / float(len(pts))))
    return labels, cur, sizes, cents


def main():
    rospy.init_node('frontier_explorer')
    FrontierExplorer()


if __name__ == '__main__':
    main()
