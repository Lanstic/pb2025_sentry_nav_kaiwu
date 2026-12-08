# Handoff（DeepSeek）— pb2025 sentry 导航

> 最近更新：2026-12-08
> 详细的问题排查过程见同目录 [`WORKLOG_ds.md`](WORKLOG_ds.md)

## 1. 一句话现状

**导航链路已跑通，比赛采用「SLAM 边建图边导航 + 预写航点巡逻」方案**（不再使用预建地图/先验点云），
实车已验证：3 点循环巡逻、`+0.5 m` 单点导航、约 8 rad/s 自转注入（小陀螺相关固件已回退）。

## 2. 当前分支与提交

| 仓库 | 分支 | 最新提交 |
|---|---|---|
| `pb2025_sentry_nav_kaiwu` | **`waypoint_test`** | `f42b292`（巡逻包 + 实测航点 + 同步队列修复 + 限速） |
| `standard_robot_pp_ros2_kaiwu` | `main` | `27573d5`（含 `imu_frame_rotator`、`cmd_mode_request`、启动脚本） |
| `sentry_ctrl`（固件） | `main` | `60263e2`（小陀螺回退版；已烧录） |

> ⚠️ Jetson 本地仓库拉不到 GitHub（网络受限），当前本地文件是最新的，但 git 提交落后。
> 网络恢复后执行：`git fetch origin && git reset --hard origin/waypoint_test`
> （注意会覆盖本地未提交改动；`livox_ros_driver2` / `point_lio` 子模块的本地改动会被重置）

## 3. 快速开始（SLAM 模式，比赛用）

```bash
# 1) 一键启动：串口驱动 + 静态 TF + IMU 中继 + nav2(SLAM)
bash ~/start_nav.sh

# 2) 等 lifecycle 全部 active（约 45 s）
grep -c "Managed nodes are active" /tmp/nav_stack.log     # 期望 2

# 3) 启动多点巡逻（自动循环）
ros2 run pb2025_waypoint_patrol waypoint_patrol --ros-args \
  -p waypoint_file:=$HOME/ros_ws/src/pb2025_sentry_nav_kaiwu/pb2025_waypoint_patrol/config/a_wp_start.csv \
  -p loop:=true -p autostart:=true
```

停止：

```bash
ros2 service call /stop_patrol std_srvs/srv/Trigger    # 只停巡逻
bash ~/stop_nav.sh                                     # 全部停止
```

RViz（含 Waypoint Editor 面板/工具）：

```bash
ros2 run rviz2 rviz2 -d \
  ~/ros_ws/install/pb2025_nav_bringup/share/pb2025_nav_bringup/rviz/nav2_default_view.rviz
```

## 4. 关键设计：航点为什么能预写

> slam_toolbox 启动时 `map→odom = 单位阵`，**`map` 坐标系原点 = 机器人启动时的位姿**。

因此只要每次**从同一位置、同一朝向**启动，预先写好的 map 坐标航点就能直接复用（误差仅来自 SLAM 漂移）。
这正好符合 RM "不允许赛前建图" 的规则。

**必须满足**：

1. **起点固定**（位置 + 朝向），建议地面做标记；
2. 航点必须在**已建图区域**内，否则规划报 `outside map bounds`；
3. 建议启动后先把场地走一遍，或按"由近到远"编排航点；
4. 巡逻时间不宜过长（SLAM 累积漂移）。

## 5. 关键文件与参数

| 文件 | 作用 |
|---|---|
| `~/start_nav.sh` | SLAM 模式启动（**比赛用这个**） |
| `~/stop_nav.sh` | 停止并清理残留 |
| `~/start_nav_map.sh` | 地图模式启动（保留但不用） |
| `/home/paimiomio/fastdds_udp_only.xml` | 禁用 Fast-DDS 共享内存（关键！否则 `/map` 大消息损坏） |
| `.../pb2025_waypoint_patrol/config/a_wp_start.csv` | 实测可用的 3 点航点 |
| `.../pb2025_nav_bringup/config/reality/nav2_params.yaml` | 导航参数（imu_topic / gravity / 限速 / camera…） |
| `standard_robot_pp_ros2/config/standard_robot_pp_ros2.yaml` | 串口 `device_name`（烧录后 USB 会换号） |

关键参数（`nav2_params.yaml`）：

```yaml
FollowPath:
  v_linear_max: 0.8        # 线速度上限（比赛实车调参）
  v_angular_max: 3.0       # 角速度上限
velocity_smoother:
  max_velocity: [0.4, 0.4, 3.0]
point_lio:
  common.imu_topic: livox/imu_rotated      # 必须走旋转后的 IMU
  mapping.gravity: [0,0,-9.81]             # 不能用旧的倾斜标定值
  mapping.extrinsic_T: [0.0, 0.12, 0.4]
```

## 6. 巡逻节点用法

```
入口：ros2 run pb2025_waypoint_patrol waypoint_patrol
CSV ：id,pose_x,pose_y,pose_z,rot_x,rot_y,rot_z,rot_w,command
command：wait:<秒>  到点停留；  skip  跳过该点
服务：/start_patrol /stop_patrol /pause_patrol /reload_waypoints（std_srvs/Trigger）
状态：/patrol_status
关键参数：loop、dwell_time、goal_timeout(60)、accept_timeout(6)、reached_radius(0.35)、retry(1)、autostart
```

> 注意：RViz `Navigation 2` 面板里的 **"Waypoint / Nav Through Poses Mode" 不要用** —— 它走
> `navigate_through_poses` action，且用的是面板自己的 pose 队列，容易空队列直接 abort。
> 正确做法：Waypoint Editor 点选 → Save WPs → 用上面的命令跑 CSV。

## 7. 已知问题 / 注意事项

| 项 | 说明 |
|---|---|
| **重复栈** | `ros2 launch` 带 respawn，只杀节点会被拉起。启动前确保 `pgrep -cf pointcloud_to_laserscan` 为 1；`start_nav.sh` 已做统一清理 |
| **Fast-DDS** | 必须带 `FASTRTPS_DEFAULT_PROFILES_FILE` 环境变量（`start_nav.sh` 已 export）；否则 `/map` 会被 SHM 损坏 |
| **串口换号** | 固件烧录/复位后 `/dev/ttyACM0` 可能变 `ttyACM1`；`by-id` 也可能消失。改 `standard_robot_pp_ros2.yaml` 的 `device_name` |
| **遥控器** | 遥控器在线时固件走 RC 通道，USB 底盘指令被忽略；上位机控制前必须关闭遥控器 |
| **USB 云台指令** | 固件要求 pitch + yaw **同时有效**才接受整条云台指令；只发 yaw 会被丢弃 |
| **`/obstacle_scan`** | 只在 SLAM 模式存在（地图模式没有） |
| **2D Pose Estimate** | 只在**地图模式**有效（SLAM 模式没有 small_gicp，`/initialpose` 无订阅者） |
| **CPU 负载** | 6 核负载常年在 12~16（point_lio ~80%、nav2 容器 ~100%）；不要同时开多余节点 |
| **`scans.pcd`** | point_lio 每次建图会覆盖 `point_lio/PCD/scans.pcd`，需要保留请复制到 `~/maps/` |

## 8. 待办 / 可继续的方向

1. **航点按场地实测补全**（当前只有 3 点示例 `a_wp_start.csv`）；
2. **起点偏移参数**：给巡逻节点加 `origin_x/origin_y/origin_yaw`，起点略有偏差时不用重写 CSV；
3. **`start_nav.sh patrol` 一步启动**：把巡逻启动做成脚本可选步骤；
4. **Jetson 仓库同步**：网络恢复后 `git reset --hard origin/waypoint_test`（先确认子模块无待保留改动）；
5. （可选）如果以后恢复用预建地图：small_gicp 需要"修正门限"或改 AMCL，相关分析见 `WORKLOG_ds.md` §5；
6. 小陀螺如需重启：三个功能提交（`de8798f`/`c2428f2`/`9714a49`）仍在 `sentry_ctrl` 历史中，但云台钉世界角问题未解决，且 GYRO 模式会导致固件启动挂死。

## 9. 验证过的数据（供回归对照）

```
odom -> base_footprint RPY   = (-0.002, 0.007, 0.014)      # 三轴全平
单点导航 0.5 m 目标            = SUCCEEDED，位移 0.360 m，2.7 s
多点巡逻（3 点循环）           = 45 s 内完成 3 个完整循环
自转注入（mode 2, 固件 8.0）   = 实测 8.06 rad/s
地图模式（已弃用）             = GICP 失败率 ~10-18%，长走廊会误匹配 2~3 m
```

## 10. 相关文档

- 详细排查过程：[`WORKLOG_ds.md`](WORKLOG_ds.md)
- 下位机/协议侧交接：`E:\RM\sentry_ctrl\handoff.md`
- 巡逻包说明：`pb2025_waypoint_patrol/README.md`
