#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
map_merge_node.py —— 多机器人占据栅格地图合并

背景
----
每台机器人各自跑 gmapping，会得到一张以自身出发地为原点的局部地图，
发布在 /robot_N/map，坐标系是 robot_N/map。多机建图时需要把这些局部地图
按已知相对位姿对齐，再叠加成一张全局地图 /map（坐标系 map），供 RViz 显示
以及后续导航使用。

本节点做的事
------------
1. 订阅各机器人的地图话题（/robot_N/map），缓存最新一张。
2. 用 TF 查询每张地图坐标系 -> 全局 map 坐标系 的变换。
   相对位姿由 launch 里的 static_transform_publisher 提供
   （map -> robot_N/map，参数就是各机器人的初始 x/y/yaw）。
3. 把每张地图用 numpy 向量化地旋转+平移到全局栅格上，按
   「占用 > 空闲 > 未知」的优先级叠加。
4. 定时发布合并后的 /map 与 /map_metadata。

设计取舍
--------
* 不依赖 ROS 的 map_merge 包，也不需要 OpenCV。栅格运算全部走 numpy，
  一张 1000x1000 的地图合并耗时在毫秒级；并且只按 publish_rate 低频发布，
  避免多机时 /map 话题把网络带宽打满。
* 只做 2D（yaw-only）刚体变换，这是地面机器人的实际情况。
* 某台机器人的 TF 还没就绪时跳过它，不阻塞其他机器人；
  等它的 TF 到位后会自动并入。
* 源地图分辨率不一致时按最近邻重采样到输出分辨率，不做插值，
  避免凭空造出障碍。

参数
----
  ~robot_names        list<string>  机器人名字列表，如 ['robot_1','robot_2']
  ~robot_map_topics   list<string>  各机器人地图话题，默认按 robot_names
                                     自动拼成 /robot_N/map
  ~world_frame        string        全局地图坐标系，默认 map
  ~resolution         double        输出分辨率，<=0 表示自动取所有地图中最细的
  ~publish_rate       double        合并地图发布频率 Hz，默认 1.0
  ~occ_thresh         int           判定为障碍的阈值，默认 65
  ~listen_timeout     double        等待 TF 的超时秒数，默认 0.2
  ~fixed_bounds       list<double>  可选，固定地图范围 [xmin, ymin, xmax, ymax]，
                                     填了就固定不动（RViz 里地图不会跳来跳去）
"""

import math
import threading

import numpy as np
import rospy

from nav_msgs.msg import OccupancyGrid
import tf2_ros

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


class MapMergeNode(object):
    def __init__(self):
        self.world_frame = rospy.get_param('~world_frame', 'map')
        self.resolution = rospy.get_param('~resolution', 0.0)
        self.publish_rate = rospy.get_param('~publish_rate', 1.0)
        self.occ_thresh = rospy.get_param('~occ_thresh', 65)
        self.listen_timeout = rospy.get_param('~listen_timeout', 0.2)

        fixed = rospy.get_param('~fixed_bounds', [])
        self.fixed_bounds = [float(v) for v in fixed] if len(fixed) == 4 else None

        robot_names = rospy.get_param('~robot_names', None)
        if not robot_names:
            raw = rospy.get_param('/robot_names', [])
            robot_names = [raw] if isinstance(raw, str) else list(raw)
        self.robot_names = [str(n) for n in robot_names]

        topics = rospy.get_param('~robot_map_topics', [])
        if not topics:
            topics = ['/%s/map' % n for n in self.robot_names]
        self.map_topics = [str(t) for t in topics]

        if len(self.map_topics) != len(self.robot_names):
            raise rospy.ROSInitException(
                'robot_names(%d) 与 robot_map_topics(%d) 数量不一致'
                % (len(self.robot_names), len(self.map_topics)))

        self._lock = threading.Lock()
        self.grids = dict((n, None) for n in self.robot_names)

        for name, topic in zip(self.robot_names, self.map_topics):
            rospy.Subscriber(topic, OccupancyGrid, self._cb, callback_args=name,
                             queue_size=1, buff_size=2 ** 24)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.map_pub = rospy.Publisher('/map', OccupancyGrid, queue_size=1, latch=True)
        self.meta_pub = rospy.Publisher('/map_metadata', OccupancyGrid,
                                        queue_size=1, latch=True)

        self._warned = set()
        rospy.loginfo('map_merge_node 启动: robots=%s world_frame=%s rate=%.2f',
                      self.robot_names, self.world_frame, self.publish_rate)

        rate = rospy.Rate(max(self.publish_rate, 0.05))
        while not rospy.is_shutdown():
            try:
                self._merge_once()
            except Exception as e:
                rospy.logwarn_throttle(5.0, '合并地图异常: %s' % e)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break

    # ------------------------------------------------------------------
    def _cb(self, msg, name):
        arr = np.asarray(msg.data, dtype=np.int16)
        with self._lock:
            self.grids[name] = (msg, arr)

    # ------------------------------------------------------------------
    def _lookup(self, src_frame):
        """查询 src_frame -> world_frame 的 (tx, ty, yaw)。查不到返回 None。"""
        if src_frame == self.world_frame:
            return (0.0, 0.0, 0.0)
        try:
            tf = self.tf_buffer.lookup_transform(
                self.world_frame, src_frame, rospy.Time(0),
                rospy.Duration(self.listen_timeout))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (t.x, t.y, yaw)

    # ------------------------------------------------------------------
    def _encode(self, src):
        """把原始占据值编码成 未知(-1) / 空闲(0) / 占用(100) 三值，便于用 max 叠加。"""
        return np.where(src >= self.occ_thresh, OCCUPIED,
                        np.where(src >= 0, FREE, UNKNOWN)).astype(np.int8)

    # ------------------------------------------------------------------
    def _merge_once(self):
        with self._lock:
            snapshot = dict(self.grids)

        placed = []
        for name in self.robot_names:
            item = snapshot.get(name)
            if item is None:
                continue
            grid, arr = item
            if arr.size != grid.info.width * grid.info.height:
                rospy.logwarn_throttle(10.0, '%s 地图数据长度与 info 不符，跳过本帧', name)
                continue
            tf = self._lookup(grid.header.frame_id)
            if tf is None:
                if name not in self._warned:
                    rospy.logwarn('等待 %s 的地图坐标系 %s -> %s 的 TF，暂不并入（请检查该机器人的 static_transform 是否发布）',
                                  name, grid.header.frame_id, self.world_frame)
                    self._warned.add(name)
                continue
            if name in self._warned:
                self._warned.discard(name)
            placed.append((name, grid, arr, tf))

        if not placed:
            return

        # --- 输出分辨率 ---
        res = self.resolution if self.resolution > 0 else \
            min(g.info.resolution for _, g, _, _ in placed)

        # --- 计算全局范围与原点 ---
        if self.fixed_bounds is not None:
            ox, oy = self.fixed_bounds[0], self.fixed_bounds[1]
            width = max(1, int(round((self.fixed_bounds[2] - ox) / res)))
            height = max(1, int(round((self.fixed_bounds[3] - oy) / res)))
        else:
            xmin = ymin = 1e18
            xmax = ymax = -1e18
            for _, grid, _, _tf in placed:
                gx0 = grid.info.origin.position.x
                gy0 = grid.info.origin.position.y
                gx1 = gx0 + grid.info.width * grid.info.resolution
                gy1 = gy0 + grid.info.height * grid.info.resolution
                for cx, cy in ((gx0, gy0), (gx1, gy0), (gx0, gy1), (gx1, gy1)):
                    wx, wy = _apply(_tf, cx, cy)
                    xmin, ymin = min(xmin, wx), min(ymin, wy)
                    xmax, ymax = max(xmax, wx), max(ymax, wy)
            # 对齐到分辨率栅格，避免每帧抖动
            ox = math.floor(xmin / res) * res
            oy = math.floor(ymin / res) * res
            width = max(1, int(math.floor((xmax - ox) / res)) + 1)
            height = max(1, int(math.floor((ymax - oy) / res)) + 1)

        merged = np.full(width * height, UNKNOWN, dtype=np.int8)

        for name, grid, arr, tf in placed:
            enc = self._encode(arr.reshape(grid.info.height, grid.info.width))
            self._paste(merged, enc, grid, tf, width, height, res, ox, oy)

        # --- 发布 ---
        now = rospy.Time.now()
        out = OccupancyGrid()
        out.header.frame_id = self.world_frame
        out.header.stamp = now
        out.info.map_load_time = now
        out.info.resolution = res
        out.info.width = width
        out.info.height = height
        out.info.origin.orientation.w = 1.0
        out.info.origin.position.x = ox
        out.info.origin.position.y = oy
        out.data = merged.astype(np.int8).tolist()
        self.map_pub.publish(out)

        meta = OccupancyGrid()
        meta.header = out.header
        meta.info = out.info
        self.meta_pub.publish(meta)

        rospy.loginfo_throttle(30.0,
                              '已合并 %d/%d 张地图: %dx%d @ %.3fm, origin=(%.2f, %.2f)',
                              len(placed), len(self.robot_names),
                              width, height, res, ox, oy)

    # ------------------------------------------------------------------
    def _paste(self, merged, enc, grid, tf, width, height, res, ox, oy):
        """
        把一张源地图变换到全局栅格并叠加。

        统一走「目标栅格 -> 世界坐标 -> 源地图栅格坐标」的反向映射 + 最近邻采样。
        这样有无旋转、分辨率是否一致都是同一条代码路径，不会出现分支不一致的 bug。
        """
        tx, ty, yaw = tf
        src_res = grid.info.resolution
        sx0 = grid.info.origin.position.x
        sy0 = grid.info.origin.position.y
        sw = grid.info.width
        sh = grid.info.height

        # 目标栅格中心的世界坐标
        xs = ox + (np.arange(width, dtype=np.float64) + 0.5) * res
        ys = oy + (np.arange(height, dtype=np.float64) + 0.5) * res
        WX, WY = np.meshgrid(xs, ys)

        # 世界坐标 -> 源地图坐标系
        c, s = math.cos(-yaw), math.sin(-yaw)
        dx = WX - tx
        dy = WY - ty
        SX = c * dx - s * dy
        SY = s * dx + c * dy

        # 源地图栅格坐标（浮点）
        U = (SX - sx0) / src_res
        V = (SY - sy0) / src_res

        # 最近邻 + 越界剔除
        ui = np.floor(U).astype(np.int64)
        vi = np.floor(V).astype(np.int64)
        valid = (ui >= 0) & (ui < sw) & (vi >= 0) & (vi < sh)
        if not valid.any():
            return

        vi_c = np.clip(vi, 0, sh - 1)
        ui_c = np.clip(ui, 0, sw - 1)
        sampled = enc[vi_c, ui_c]

        # 编码已保证 未知(-1) < 空闲(0) < 占用(100)，所以直接逐元素取最大即可。
        # 越界处填 未知(-1)，不会覆盖已有信息。
        merged_2d = merged.reshape(height, width)
        np.maximum(merged_2d, np.where(valid, sampled, UNKNOWN), out=merged_2d)


def _apply(tf, x, y):
    tx, ty, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x - s * y + tx, s * x + c * y + ty


def main():
    rospy.init_node('map_merge_node')
    MapMergeNode()


if __name__ == '__main__':
    main()
