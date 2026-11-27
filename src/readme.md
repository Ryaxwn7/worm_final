# code1003 多机协同建图 / 导航 使用说明

本文档说明如何把 **同一份 code1003 工程** 放到多台机器人上，连接同一个 ROS master
互不冲突地运行，并提供单机建图、多机建图、多机导航、多机自主建图四套启动方式。

---

## 0. 改造概览

### 0.1 三个隔离参数

整套改造围绕三个参数展开，所有 launch 都统一使用：

| 参数 | 单机取值 | 多机取值 | 作用 |
|---|---|---|---|
| `robot_name` | `""`（留空） | `robot_1` / `robot_2` | 机器人名字 |
| `ns` | `/` | `/robot_1` | **话题**命名空间 |
| `tf_prefix` | `""` | `robot_1/` | **TF 坐标系**前缀 |

派生关系（在 launch 里自动算好，只需改 `robot_name`）：
```
ns        = /$(arg robot_name)
tf_prefix = $(arg robot_name)/
```

### 0.2 改造了哪些文件

**新增包 `multi_robot_utils/`**
- `map_merge_node.py` —— 多机地图合并（纯 numpy，不依赖 map_merge 包）
- `frontier_explorer.py` —— frontier 检测与「最近机器人优先」分配
- `goal_relay.py` —— 人工目标点转发（RViz 依次给不同机器人下发）

**新增 launch（`turn_on_wheeltec_robot/launch/`）**
- `single_mapping.launch` 单机建图
- `multi_mapping.launch` 多机建图
- `multi_navigation.launch` 多机导航
- `multi_auto_mapping.launch` 多机自主建图
- `map_merge.launch` 地图合并节点（独立版，一般不用手动跑）

**改造原有 launch（加参数，行为向后兼容）**
- `mapping.launch` / `navigation.launch` —— 加命名空间分组、串口参数
- `turn_on_wheeltec_robot.launch` —— 往下传 `tf_prefix` 等
- `include/base_serial.launch` —— TF 前缀 + 串口参数化
- `include/robot_pose_ekf.launch` —— TF 前缀
- `include/algorithm_gmapping.launch` —— TF 前缀 + 独立 `map_frame`
- `include/amcl.launch` —— `global_frame` 与 `odom/base_frame` 分离
- `include/teb_local_planner.launch` / `dwa_local_planner.launch` —— 覆盖 yaml 里写死的坐标系
- `robot_model_visualization.launch` —— 114 处静态 TF 全部加前缀；URDF 可视化可关闭
- `wheeltec_lidar.launch` —— 全局参数 `/rplidarNode/...` 改相对路径（**这是多机冲突的隐藏源头**）
- `rplidar_ros/launch/rplidar_a*.launch` —— `frame_id` / `serial_port` 参数化

**其他**
- `turn_on_wheeltec_robot/scripts/pub_initial_pose.py` —— 启动时下发初始位姿
- `turn_on_wheeltec_robot/CMakeLists.txt` —— 安装 python 脚本

### 0.3 关键设计：地图坐标系怎么隔离

这是最容易出错的地方，务必理解。

**多机建图时**（gmapping），每台机器人产出**独立的地图帧**：

```
robot_1 的 TF 树：  robot_1/map ──gmapping──> robot_1/odom_combined ──ekf──> robot_1/base_footprint ──> robot_1/laser
robot_2 的 TF 树：  robot_2/map ──gmapping──> robot_2/odom_combined ──ekf──> robot_2/base_footprint ──> robot_2/laser
```

因为每台机器人的 `map` 帧都带前缀，gmapping 发布的 `map → odom` TF 互不冲突。

然后用一条静态 TF 把各局部地图挂到**全局 map** 下（由 launch 按初始位姿建立）：
```
map ──(init_x, init_y, init_yaw)──> robot_1/map
map ──(init_x, init_y, init_yaw)──> robot_2/map
```
`map_merge_node` 就是靠这两条 TF 把各局部地图对齐后叠加，发布全局 `/map`。

**多机导航时**（AMCL），所有机器人**共享**全局地图帧，但 odom/base 仍带前缀：
```
map ──amcl(robot_1)──> robot_1/odom_combined ──ekf──> robot_1/base_footprint ──> robot_1/laser
map ──amcl(robot_2)──> robot_2/odom_combined ──ekf──> robot_2/base_footprint ──> robot_2/laser
```
所以 `amcl.launch` 里 `global_frame_id` 不加前缀，而 `odom_frame_id` / `base_frame_id` 加前缀。

**自主建图时**，`move_base` 用本机局部地图 `robot_N/map`（更及时），
而 frontier 分配用全局合并地图（避免两台机器人抢同一个点），
两者靠上面那条静态 TF 关联。

---

## 1. 依赖准备

在**每台机器人**上都要装齐：

```bash
sudo apt install ros-melodic-gmapping ros-melodic-map-server ros-melodic-amcl \
                 ros-melodic-move-base ros-melodic-teb-local-planner \
                 ros-melodic-robot-pose-ekf python-scipy python-numpy
```

`python-scipy` 是 frontier 连通域聚类用的，缺了探索节点会自动退化为不分配目标并打印警告。

**只有一台**需要跑合并/分配节点（逻辑负担集中点），但所有机器人都要能连到 master。

---

## 2. 单机建图

行为与改造前完全一致，话题是 `/scan`、`/odom`、`/map`，TF 无前缀。

```bash
roslaunch turn_on_wheeltec_robot single_mapping.launch
```

指定车型 / 雷达：
```bash
roslaunch turn_on_wheeltec_robot single_mapping.launch \
  car_mode:=mini_mec lidar_port:=/dev/wheeltec_lidar
```

建图完成后保存：
```bash
rosrun map_server map_saver -f ~/my_map
```

> 单机也支持命名空间写法，方便你统一验证多机链路：
> `roslaunch turn_on_wheeltec_robot single_mapping.launch` 内部传的就是空 robot_name。

---

## 3. 多机建图

### 3.1 前置：同一个 ROS master

每台机器人都要指向同一台 master（比如机器人 1）：
```bash
export ROS_MASTER_URI=http://192.168.1.10:11311
roscore   # 只在 master 那台上执行一次
```
在 master 那台之外的所有机器人都**不要**执行 `roscore`。

### 3.2 关键：填写各机器人的初始位姿

gmapping 不知道别的机器人在哪，每张局部地图的原点都是「自己启动时的位置」。
所以必须实测各机器人的相对位置，作为 `init_x/init_y/init_yaw` 传入。

> **小场地偷懒法**：如果几台机器人背靠背放在同一个房间、彼此相距不到 0.5m，
> 可以全部填 0，误差能被后续 AMCL 容忍。
> **大场地务必实测**，否则合并后各机器人的地图会整体错位，机器人会撞墙。

### 3.3 启动

假设两台机器人，robot_1 在 (0, 0, 0°)，robot_2 在 (3, 0, 90°)。

**机器人 1**（同时跑地图合并）：
```bash
export ROS_MASTER_URI=http://192.168.1.10:11311
roslaunch turn_on_wheeltec_robot multi_mapping.launch \
  robot_name:=robot_1 \
  init_x:=0.0 init_y:=0.0 init_yaw:=0.0 \
  robot_names:=robot_1,robot_2 \
  run_map_merge:=true
```

**机器人 2**：
```bash
export ROS_MASTER_URI=http://192.168.1.10:11311
roslaunch turn_on_wheeltec_robot multi_mapping.launch \
  robot_name:=robot_2 \
  init_x:=3.0 init_y:=0.0 init_yaw:=1.5708 \
  robot_names:=robot_1,robot_2 \
  run_map_merge:=false
```

**三台、四台同理**：每台加 `init_*`，并且**只有一台** `run_map_merge:=true`。

### 3.4 检查是否正常

```bash
# 应该能看到 2 个不同坐标系
rosrun tf tf_echo map robot_1/base_footprint
rostopic list | grep map
#   /map           <- 合并地图
#   /robot_1/map   <- 局部地图
#   /robot_2/map
```

RViz：Fixed Frame 选 `map`，加 Map 显示器 Topic 选 `/map`。

### 3.5 保存合并地图

```bash
rosrun map_server map_saver -f ~/my_multi_map
```

---

## 4. 多机导航（人工在 RViz 依次给不同机器人下目标）

前提：已有第 3 节保存的合并地图 `~/my_multi_map.yaml`。

### 4.1 启动

**机器人 1**（同时提供地图服务 + 目标中转）：
```bash
roslaunch turn_on_wheeltec_robot multi_navigation.launch \
  robot_name:=robot_1 \
  robot_names:=robot_1,robot_2 \
  map_file:=$HOME/my_multi_map.yaml \
  initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=0.0 \
  start_map_server:=true start_goal_relay:=true
```

**机器人 2**：
```bash
roslaunch turn_on_wheeltec_robot multi_navigation.launch \
  robot_name:=robot_2 \
  robot_names:=robot_1,robot_2 \
  map_file:=$HOME/my_multi_map.yaml \
  initial_pose_x:=3.0 initial_pose_y:=0.0 initial_pose_yaw:=1.5708 \
  start_map_server:=false
```

> `initial_pose_*` 必须是各机器人在**同一张全局地图**里的真实位姿，填错 AMCL 会收敛到错误位置。

### 4.2 在 RViz 里依次给不同机器人下目标

1. Fixed Frame 选 `map`
2. 选中 **"2D Nav Goal"** 工具，把它的 **Topic 改成 `/goal_command`**
3. 选机器人（只发一次，之后可以连续点）：
   ```bash
   rostopic pub /goal_target std_msgs/String "robot_2"
   ```
4. 在地图上点击 → 目标发给 robot_2
5. 换机器人：
   ```bash
   rostopic pub /goal_target std_msgs/String "robot_1"
   ```
6. 取消选择：
   ```bash
   rostopic pub /goal_target std_msgs/String ""
   ```

> **为什么不用直接点 `/robot_N/move_base_simple_goal`**：
> RViz 的目标工具一次只绑一个话题，N 台机器人要改 N 次 Topic，很烦。
> 用 `goal_relay` 中转后只改 `/goal_target` 一个话题，RViz 侧配置一次到位。

---

## 5. 多机自主建图（frontier 自动探索）

不用人工下目标，机器人自己找未知区域边界（frontier）去探索。

### 5.1 启动

**机器人 1**（同时跑合并 + frontier 分配）：
```bash
roslaunch turn_on_wheeltec_robot multi_auto_mapping.launch \
  robot_name:=robot_1 \
  init_x:=0.0 init_y:=0.0 init_yaw:=0.0 \
  robot_names:=robot_1,robot_2 \
  run_map_merge:=true run_frontier_explorer:=true
```

**机器人 2**：
```bash
roslaunch turn_on_wheeltec_robot multi_auto_mapping.launch \
  robot_name:=robot_2 \
  init_x:=3.0 init_y:=0.0 init_yaw:=1.5708 \
  robot_names:=robot_1,robot_2 \
  run_map_merge:=false run_frontier_explorer:=false
```

### 5.2 算法（相比你原来的 RRT 方案简化了很多）

1. 订阅合并地图 `/map`，用 numpy 找出所有 frontier（未知格且四邻域有已知格）
2. 按 0.4m 粗化网格做**连通域聚类**，每个聚类取质心作为候选探索点
3. 过滤掉离所有机器人太近（<0.8m）或太远（>15m）的点
4. **贪心分配**：按聚类大小降序遍历，每个点分给**最近的空闲机器人**；
   一台机器人同时只接一个任务
5. 发布目标到 `/robot_N/move_base_simple_goal`
6. 订阅 `move_base/status`，收到 SUCCEEDED/ABORTED 后释放该机器人，
   并把该点拉黑 30 秒，避免反复去够不着的点

**相比 RRT 的优势**：
- 没有 RRT 采样、没有 `info_radius` 内的机器人间通信协商
- 计算量只与地图栅格数**线性相关**，与机器人数几乎无关
- 通信只有低频的合并地图（默认 1Hz）+ 稀疏目标点，机器人数上到 4~6 台压力也不大

### 5.3 RViz 观察

| 显示器 | Topic | 含义 |
|---|---|---|
| Map | `/map` | 全局合并地图 |
| Map | `/robot_1/map` | 本机局部地图（move_base 实际用的） |
| MarkerArray | `/frontier_markers` | 蓝点=frontier 候选，绿球=空闲机器人，橙球=忙碌机器人 |
| LaserScan | `/robot_1/scan` | 本机雷达 |

### 5.4 调参

```bash
# 分配周期（默认 1.0s）
run_frontier_explorer 的 assign_period:=0.5

# frontier 聚类粗化分辨率（默认 0.4m，越大点越少越稳）
cluster_res:=0.6

# 排除离机器人太近的点（默认 0.8m）
min_frontier_dist:=1.5

# 探索最远距离（默认 15m）
max_frontier_dist:=20.0

# 到达后拉黑时长（默认 30s）
blacklist_time:=60.0
```

常见现象 → 参数：

| 现象 | 调整 |
|---|---|
| frontier 点太碎、分配抖动 | `cluster_res` 增大，`min_cluster_size` 增大 |
| 机器人跑得太散 | `min_frontier_dist` 增大 |
| 不敢去远处，探索慢 | `max_frontier_dist` 增大 |
| 反复去够不着的点 | `blacklist_time` 增大 |
| 分配跟不上变化 | `assign_period` 减小（注意 CPU） |
| 合并地图卡顿 | `merge_rate` 降到 0.5 |

---

## 6. 单机与多机的兼容性保证

所有改造都遵循「**参数默认空 = 改造前行为**」：

| 场景 | 单机 launch | 结果 |
|---|---|---|
| 单机建图 | `single_mapping.launch` | `/scan` `/odom` `/map`，TF 无前缀，与改造前一致 |
| 单机导航 | `navigation.launch` | 同上 |
| 多机建图 | `multi_mapping.launch` | `/robot_N/*` 话题 + `robot_N/*` TF 帧 |
| 多机导航 | `multi_navigation.launch` | 共享 `/map`，各自 `robot_N/*` TF |

所以**旧命令依然可用**，不需要为了新功能改坏原有流程。

---

## 7. 常见问题排查

### 7.1 `Unable to communicate with master`

各机器人 `ROS_MASTER_URI` 没指向同一台。检查：
```bash
echo $ROS_MASTER_URI
rosnode list
```

### 7.2 TF 报错 `Look up for frame failed` / `map` 不存在

- 多机建图：确认 `run_map_merge:=true` 的那台已启动，`rostopic echo /map` 有输出
- 多机导航：确认某台 `start_map_server:=true`

### 7.3 两台机器人位置/地图重叠到一起（错位）

初始位姿 `init_x/init_y/init_yaw` 填错或都填了 0。用
```bash
rosrun tf tf_echo map robot_1/base_footprint
rosrun tf tf_echo map robot_2/base_footprint
```
对比两者距离是否等于实际物理距离。

### 7.4 TF 冲突警告（`TF_REPEATED_DATA` / 多个 parent）

检查是否有两台机器人都在跑 `robot_state_publisher`。多机 launch 已强制
`enable_urdf:=false`，如果你手动启动过 URDF 可视化节点，把它关掉。

### 7.5 合并地图不更新 / 只有一台机器人的地图

```bash
rostopic hz /map                       # 合并节点在跑吗
rostopic echo /robot_2/map -n1 | head  # 局部地图有数据吗
rosrun tf tf_echo map robot_2/map      # 静态 TF 发布了吗
```
`map_merge_node` 会打印「等待 robot_2 的地图坐标系 ... 的 TF」，
说明是静态 TF 没建立，而不是合并算法的问题。

### 7.6 frontier 探索不动，也不报警

多半是缺 scipy：
```bash
python -c "import scipy; print(scipy.__version__)"
sudo apt install python-scipy
```

### 7.7 雷达和 IMU 抢同一个串口

`/dev/ttyUSB0` 顺序错乱。必须用 udev 固定别名：
- 下位机 `/dev/wheeltec_controller`
- 雷达 `/dev/wheeltec_lidar`
- 外置 IMU `/dev/witmotion_imu`

各 launch 已参数化串口名，改 udev 规则即可，不用改代码。

### 7.8 gmapping 报 `MessageFilter [target=odom_combined]`

`robot_pose_ekf` 没起来。确认 `ns` 参数正确传下去了（TF 前缀要与 gmapping 的 `odom_frame` 一致）。
```bash
rosrun rqt_tf_tree rqt_tf_tree   # 看 TF 树是否连通
```

---

## 8. 命令速查

```bash
# ---- 单机 ----
roslaunch turn_on_wheeltec_robot single_mapping.launch
roslaunch turn_on_wheeltec_robot navigation.launch

# ---- 多机建图 ----
# robot_1
roslaunch turn_on_wheeltec_robot multi_mapping.launch \
  robot_name:=robot_1 init_x:=0.0 init_y:=0.0 init_yaw:=0.0 \
  robot_names:=robot_1,robot_2 run_map_merge:=true
# robot_2
roslaunch turn_on_wheeltec_robot multi_mapping.launch \
  robot_name:=robot_2 init_x:=3.0 init_y:=0.0 init_yaw:=1.5708 \
  robot_names:=robot_1,robot_2 run_map_merge:=false

# ---- 多机导航 ----
roslaunch turn_on_wheeltec_robot multi_navigation.launch \
  robot_name:=robot_1 robot_names:=robot_1,robot_2 \
  map_file:=$HOME/my_multi_map.yaml \
  initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=0.0 \
  start_map_server:=true start_goal_relay:=true

# RViz 里给 robot_2 下目标
rostopic pub /goal_target std_msgs/String "robot_2"

# ---- 多机自主建图 ----
roslaunch turn_on_wheeltec_robot multi_auto_mapping.launch \
  robot_name:=robot_1 init_x:=0.0 init_y:=0.0 init_yaw:=0.0 \
  robot_names:=robot_1,robot_2 \
  run_map_merge:=true run_frontier_explorer:=true

# ---- 调试工具 ----
rostopic hz /map
rosrun tf tf_echo map robot_1/base_footprint
rosrun map_server map_saver -f ~/my_multi_map
```

---

## 9. 扩展到更多机器人

只需要三步，不用改任何代码：

1. `robot_names:=robot_1,robot_2,robot_3,robot_4`
2. 每台加自己的 `init_x/init_y/init_yaw`
3. 仍只有一台 `run_map_merge:=true`（自主建图时 `run_frontier_explorer` 也只一台）

节点数量上，单台机器人的计算量不变（gmapping / move_base 各自算各自的局部地图），
只有 master 那台多跑一个合并节点和一个分配节点。
