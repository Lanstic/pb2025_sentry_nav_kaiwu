# pb2025_waypoint_patrol

多点循环巡逻节点：**通过话题 `/goal_pose` 发布目标**驱动 Nav2，而不是调用 `FollowWaypoints` action。

## 为什么用话题而不是 action

Nav2 的 `bt_navigator` 本身订阅 `/goal_pose`（`geometry_msgs/PoseStamped`，RViz 的 "2D Goal Pose" 走的就是这条），
所以巡逻只需要发布目标。完成情况通过**只读订阅** `/navigate_to_pose/_action/status` 观察，
另有一条 TF 距离兜底，防止状态流丢失时卡死。

## 航点文件格式

与 `waypoint_editor`（RViz 插件）保存的 CSV 完全一致：

```
id,pose_x,pose_y,pose_z,rot_x,rot_y,rot_z,rot_w,command
0,0.60,0.00,0.0,0.0,0.0,0.0,1.0,wait:1.0
1,0.60,0.60,0.0,0.0,0.0,0.0,1.0,wait:1.5
2,0.00,0.60,0.0,0.0,0.0,0.0,1.0,
```

`command` 列支持（逗号或分号分隔的多个 token）：

| token | 含义 |
|---|---|
| `wait:<秒>` | 到达该点后停留若干秒再前往下一点 |
| `skip` | 跳过该点 |

## 运行

```bash
colcon build --packages-select pb2025_waypoint_patrol
source install/setup.bash

# 用示例航点，自动开始循环
ros2 run pb2025_waypoint_patrol waypoint_patrol --ros-args \
  -p waypoint_file:=/path/to/waypoints.csv -p loop:=true -p autostart:=true

# 或启动后再用服务控制
ros2 service call /start_patrol     std_srvs/srv/Trigger
ros2 service call /stop_patrol      std_srvs/srv/Trigger
ros2 service call /pause_patrol     std_srvs/srv/Trigger   # 再次调用恢复
ros2 service call /reload_waypoints std_srvs/srv/Trigger
```

## 主要参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `waypoint_file` | "" | CSV 路径 |
| `loop` | true | 走完是否循环 |
| `dwell_time` | 0.0 | 默认停留时间（被 `wait:` 覆盖） |
| `goal_timeout` | 60.0 | 单点超时（秒） |
| `accept_timeout` | 6.0 | 目标发布后迟迟没被 Nav2 接受则判失败 |
| `reached_radius` | 0.35 | TF 兜底判定到达的半径（米） |
| `retry` | 1 | 单点失败重试次数，用尽后跳过 |
| `autostart` | false | 启动即开始巡逻 |

## 话题

| 方向 | 话题 | 类型 |
|---|---|---|
| 发布 | `/goal_pose` | `geometry_msgs/PoseStamped` |
| 发布 | `/patrol_status` | `std_msgs/String`（状态/当前航点/距离） |
| 订阅 | `/navigate_to_pose/_action/status` | `action_msgs/GoalStatusArray`（只读） |

## 已知注意点

1. SLAM 模式下 `map→odom` 会被修正，**地图坐标会漂移**；长时间存档的航点可能失效，测试时建议按当前位姿现场生成航点。
2. 与 `waypoint_editor` 配合时，编辑器保存的 CSV 可直接被本节点读取。

## 关于比赛（RM 规则不允许赛前建图）的用法

RM 规则不允许赛前建图，因此实际比赛时只能**边建图边导航**（`bash ~/start_nav.sh`，SLAM 模式）。
这时不需要任何地图文件或先验点云，航点可以直接预先写好，原因是：

> slam_toolbox 启动时 `map→odom` 为单位阵，**`map` 坐标系原点 = 机器人启动时的位姿**。

所以只要每次从**同一位置、同一朝向**启动，预先写好的 map 坐标航点即可复用（误差仅来自 SLAM 漂移）。

使用步骤：

```bash
# 1) 起 SLAM（建图 + 导航同时进行）
bash ~/start_nav.sh

# 2) 等 lifecycle 全部 active 后启动巡逻
ros2 run pb2025_waypoint_patrol waypoint_patrol --ros-args \
  -p waypoint_file:=$HOME/ros_ws/src/pb2025_sentry_nav_kaiwu/pb2025_waypoint_patrol/config/a_wp_start.csv \
  -p loop:=true -p autostart:=true
```

注意事项：

1. **起点必须固定**（位置 + 朝向），否则整组航点会整体平移/旋转；
2. 航点必须在**已建图区域**内，否则规划报 `outside map bounds`；
3. 建议启动后先把场地走一遍再巡逻，或按“由近到远”编排航点；
4. 长时间巡逻 SLAM 会有累积漂移，航点数量不宜过多；
5. 现场可用 RViz 的 Waypoint Editor 在实时 SLAM 地图上微调后重新保存 CSV。

示例文件：

| 文件 | 说明 |
|---|---|
| `config/waypoints_example.csv` | 四角示例（±0.5 m） |
| `config/a_wp_start.csv` | 实测可用的一组场地航点（3 点） |
