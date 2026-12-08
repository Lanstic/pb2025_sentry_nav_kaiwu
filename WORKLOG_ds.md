# 工作记录（DeepSeek 侧）：pb2025 sentry 导航

> 记录时间：2026-12-01 ~ 2026-12-08
> 对象：`paimiomio@192.168.5.157`（Jetson Orin / Ubuntu 22.04 / ROS 2 Humble）
> 仓库：`pb2025_sentry_nav_kaiwu`（导航）、`standard_robot_pp_ros2_kaiwu`（驱动）、`sentry_ctrl`（下位机固件）

本文按"遇到什么问题 → 根因是什么 → 改了什么 → 怎么验证"组织，便于以后回查。
**结论性内容在最后一节 `8. 结论与决策`，赶时间可以直接看那里。**

---

## 0. 环境速查

| 项 | 值 |
|---|---|
| Jetson | `paimiomio@192.168.5.157`（另有 `192.168.123.50` 网口） |
| 工作空间 | `~/ros_ws`，源码在 `~/ros_ws/src/` |
| 导航仓库 | `~/ros_ws/src/pb2025_sentry_nav_kaiwu` |
| 驱动仓库 | `~/ros_ws/src/standard_robot_pp_ros2_kaiwu` |
| 配套包 | `~/ros_ws/src/sentry_robot_comm`（内容同步自驱动仓库 `companion_packages/`） |
| 固件仓库 | Windows `E:\RM\sentry_ctrl` |
| 启动脚本 | `~/start_nav.sh`（SLAM 模式）、`~/start_nav_map.sh`（地图模式） |
| 停止脚本 | `~/stop_nav.sh` |
| Fast-DDS 配置 | `/home/paimiomio/fastdds_udp_only.xml`（仅 UDP，禁用共享内存） |
| 烧录工具 | Keil CLI `D:\keil5\C51\UV4\UV4.exe` + OpenOCD `C:\OpenOCD-20260302-0.12.0\bin\openocd.exe`（DAP-Link） |

---

## 1. 启动与建图链路

### 1.1 `rosdep install` 报 `given path 'src' does not exist`

**根因**：仓库被 clone 到了 `~/ros_ws` 根目录，而不是 `~/ros_ws/src/`。
**处理**：把包目录移进 `~/ros_ws/src/` → `rosdep install` 通过。

### 1.2 Livox MID-360S 收不到点云

**现象**：驱动能找到设备，但只有 56000 端口的广播，没有点云/IMU 数据。
**根因**：设备 `dev_type = 35`（`kLivoxLidarTypeMid360s`），而 `livox_ros_driver2 1.1.0` 不认识这个型号。
**处理**：
- 升级 `livox_ros_driver2` 到 upstream **1.2.6**（子模块内 2 个本地 commit，**未推送**）；
- `Livox-SDK2` 升到 ≥ 1.3.1；
- 1.2.6 里 `xfer_format: 4` 已移除 → 配置改成 `1`；
- `DISTRO_ROS` 环境变量缺失导致 CMake 找错 rosidl 分支 → 驱动里加了自动探测。

### 1.3 【核心问题】IMU 与点云不在同一坐标系 → 姿态倾斜

**现象**：
- 规划一直 `ABORTED`、`/map` 只有几百个栅格；
- `odom→base_footprint` 的 RPY 里 roll ≈ 0.74、pitch ≈ 0.69（约 42° 倾斜）。

**排查**：
- 实测 `/livox/imu` 的加速度为 `(-0.869, 0, 0.494)` —— **重力方向与 z 轴差 60°**，说明 IMU 仍是**原始倾斜雷达系**；
- 而点云已经被驱动的 `extrinsic_parameter`（pitch 60°、yaw 90°）旋转到 base 系；
- point_lio 以为两者的坐标系相同，于是把 60° 安装角当作"世界倾斜"吸收进了姿态估计。

**处理**：
1. 新增节点 `sentry_robot_comm/imu_frame_rotator.py`：
   - 订阅 `/livox/imu`，按 `rpy=(0, 60°, 90°)` 旋转 `linear_acceleration` 与 `angular_velocity`；
   - 发布 `/livox/imu_rotated`；
   - 集成进 `rm_navigation_reality_launch.py`（参数 `use_imu_rotator`，默认 True）。
2. `nav2_params.yaml`：
   - `imu_topic: livox/imu_rotated`；
   - `extrinsic_T: [0.0, 0.12, 0.4]`（雷达相对 base 的安装偏移）；
   - **`gravity` / `gravity_init` 恢复 `[0,0,-9.81]`**（原值是 `[0, 0.5305, -0.8384]`，为倾斜 IMU 标定的遗留；`acos(0.8384)=33°`，正好等于观测到的 32° roll）。

**验证**：`odom→base_footprint RPY = (-0.002, 0.007, 0.014)`（三轴全平）；首台 SLAM 地图从 207 格恢复到 4.4 万格；`compute_path_to_pose` 从 ABORTED 变 SUCCEEDED。

### 1.4 重复栈导致 CPU 打满、地图为空

**现象**：`terrain_analysis`、`pointcloud_to_laserscan`、`joy_node` 各有 3 份；load 28；`/map` 只有 207 个已知栅格，规划全 ABORTED。
**根因**：`ros2 launch` 默认 `use_respawn:=True`，只杀节点会被 launch 反复拉起；多轮启动累积成多套栈，且多个驱动进程抢 `/dev/ttyACM0`。
**处理**：
- 启动脚本统一先 `pkill -9 -f "ros2 launch"`，再 `pkill -9 -f "$HOME/ros_ws/install"` / `/opt/ros/humble/lib`；
- 驱动与导航全部 `use_respawn:=False`；
- 启动作业后自检 `launch/driver/串口占用/lifecycle` 数量。

### 1.5 实车导航验证

0.5 m 目标 → `status=4 SUCCEEDED`，实际位移 0.360 m（在 `xy_goal_tolerance: 0.15` 内），峰值 0.168 m/s。

---

## 2. 小陀螺（**已回退**，仅存档）

> 结论：实车效果不佳，固件已回退到 `f4ce277` 状态；3 个功能提交保留在 git 历史里，需要时可 revert 回来。

### 2.1 固件原有能力

- `CHASSIS_AUTO_SPIN`：**经典小陀螺**，遥控器拨杆打中位（或双杆下 + Ctrl+Z）触发；目标 9.5 rad/s，1.2 s 立方软启动；注释即 "gimbal keeps global angle"。
- `chassis_swing_control()`：正弦摆动，**全仓库无调用点，是死代码**。

### 2.2 做过的固件改动（3 个提交）

| 提交 | 内容 |
|---|---|
| `de8798f` | `robot_comm_get_mode_request()` 读 0x01 的 `tracking` 字节（该字段原本定义了但**全工程从未读取**）；`chassis_jetson_control()` 里注入自转（0.4 → 8.0 rad/s，1.2 s 软启动） |
| `c2428f2` | `tracking == 3` → `CHASSIS_AUTO_SPIN`；小陀螺模式下平移速度优先取 USB |
| `9714a49` | 修 `gimbal_remote_forced_priority()`：原来只判 `toe_is_error`，遥控器断电后 `rc` 结构残留"拨杆在下"的旧值 → `remote_override` 恒真 → **USB 云台指令永久被屏蔽**；补 `toe_is_lost` 判断 |

### 2.3 驱动与上位机改动

- 驱动：`packet_typedef.hpp` 的 `bool tracking` → `uint8_t`（bool 只能表达 0/1，发不出模式值）；新增订阅 `/cmd_mode_request`（`example_interfaces/UInt8`），TX 时写入 `tracking`。
- 新节点（都在 `sentry_robot_comm`）：
  - `nav_spin_trigger`：`/cmd_vel` 有速度 >0.05 m/s 持续 0.5 s → 发模式请求；停 2 s → 关；
  - `nav_yaw_offset`：自转期间冻结"导航看到的朝向"；
  - `gimbal_hold`：试图让云台钉住世界角（未成功）；
  - `gimbal_spin`：让云台按固定速率转（早期方案，已弃用）。

### 2.4 踩坑（重要）

1. **`GIMBAL_ABSOLUTE_ANGLE`（GYRO 模式）会让固件启动挂死**：烧录后 USB 完全不枚举（`device descriptor read error -110`），芯片停在异常状态。已回滚，只用 ENCODE。
2. **云台指令必须 pitch + yaw 同时有效**：固件 `parse_command` 里两者都校验通过才接受整条云台指令；只发 `gimbal_yaw_joint` 时 pitch 是 NaN → 整条被丢弃。
3. **`gimbal_hold` 符号标定未收敛**：两种符号都形成正反馈，实测 1.2 s 云台转了 960°（runaway），必须立刻停。
4. **实测有效的部分**：mode 2 注入自转（实测 8.06 rad/s）、mode 3 经典小陀螺（底盘确实转）、`nav_yaw_offset` 冻结朝向（自转 9 s 期间导航 yaw 漂移仅 ±0.002 rad）。

---

## 3. 导航稳定性修复（这些**保留**）

### 3.1 Fast-DDS 共享内存损坏大消息 → RViz 发不了 goal

**现象**：RViz `Send goal call failed`；costmap 反复报 `Received map message is malformed. Rejecting.`；`/map`（约 1 MB）收不到有效数据。
**根因**：整晚日志里的 `RTPS_TRANSPORT_SHM ... open_and_lock_file failed` —— Fast-DDS 共享内存传输在损坏大消息。
**处理**：
- 新建 `/home/paimiomio/fastdds_udp_only.xml`（`useBuiltinTransports=false` + 仅 UDPv4 传输）；
- `start_nav.sh` 里 `export FASTRTPS_DEFAULT_PROFILES_FILE=...`；
- 启动前清 `/dev/shm/fastrtps_*`。
**验证**：`malformed` 计数归零，`/odometry` 恢复 ~16 Hz，规划 SUCCEEDED。

### 3.2 `sensor_scan_generation` 时间同步永远配不上对

**现象**：`loam_interface` 报 `TF lookup failed: base_footprint does not exist`；`odom→base_footprint` 时有时无。
**根因**：`/lidar_odometry` 高达 625 Hz，而 `/registered_scan` 只有 ~5 Hz 且**早约 1 s**；同步队列只有 100 条（覆盖 0.16 s）→ 永远无法配对 → 不发布 TF。
**处理**：`SyncPolicy(100)` → `SyncPolicy(8000)`。
**验证**：`/odometry` 恢复 ~12–16 Hz，TF 树完整。

### 3.3 `point_lio: imu loop back, clear deque`

**现象**：反复刷该错误，随即位姿跳变 → costmap `Robot is out of bounds` → 规划全 ABORTED。
**根因**：IMU 时间戳出现回退，point_lio 会清空 IMU 队列。
**处理**：在 `imu_frame_rotator` 里强制时间戳**严格单调递增**（回退时用 `last + 1µs`）。
**验证**：错误计数归零；地图从 5×0.9 m 恢复到 15×18 m。

### 3.4 `nav_yaw_offset` 占 60% CPU

**根因**：订阅 600 Hz 的 `/lidar_odometry` 并逐条反序列化 `nav_msgs/Odometry`（带协方差数组）非常贵。
**处理**：改为按固件斜坡模型积分（3 rad/s、1.2 s 软启动），50 Hz 定时器发布。
**验证**：CPU 60% → 18%。

### 3.5 串口设备名错位

**现象**：固件烧录/复位后 USB 重新枚举成 `/dev/ttyACM1`，驱动写死 `ttyACM0` → `Open serial port failed`，或表现为 `CRC8 error` 乱码。
**处理**：`standard_robot_pp_ros2/config/standard_robot_pp_ros2.yaml` 的 `device_name` 改成实际存在的 `/dev/ttyACM*`（by-id 消失时用 ACM 名）。

---

## 4. 多点巡逻（`waypoint_test` 分支）

### 4.1 为什么用 `/goal_pose` 而不是 action

Nav2 的 `bt_navigator` 本身订阅 `/goal_pose`（`geometry_msgs/PoseStamped`，RViz 的 "2D Goal Pose" 走的就是这条）。
所以巡逻可以**只发布目标**，不调用 `FollowWaypoints` / `NavigateThroughPoses` action。
完成情况用**只读订阅** `/navigate_to_pose/_action/status` 观察（不产生 action 调用）。

实测确认：`ros2 topic info /goal_pose` → `Subscription count: 1`。

### 4.2 `pb2025_waypoint_patrol`（新包，Python）

| 项 | 内容 |
|---|---|
| 输入 | CSV，格式与 `waypoint_editor` 一致：`id,pose_x,pose_y,pose_z,rot_x,rot_y,rot_z,rot_w,command` |
| `command` | `wait:<秒>` 到点停留；`skip` 跳过该点 |
| 输出 | `/goal_pose`（PoseStamped）、`/patrol_status`（String） |
| 订阅 | `/navigate_to_pose/_action/status`、TF `map→base_footprint` |
| 服务 | `start_patrol` / `stop_patrol` / `pause_patrol` / `reload_waypoints`（`std_srvs/Trigger`） |
| 参数 | `waypoint_file`、`loop`、`dwell_time`、`goal_timeout`、`accept_timeout`、`reached_radius`、`retry`、`autostart` |

**状态机**：`IDLE → WAIT_ACTIVE → RUNNING → DWELL → 下一点`，两条完成通道：
1. 状态通道：只认"本次发布之后出现、且 goal_id 匹配"的 SUCCEEDED；
2. TF 兜底：距目标 < `reached_radius` 持续 1 s 也算到达（防状态丢失卡死）。

**踩坑**：
- `GoalStatusArray` 会保留历史目标状态 → 一开始把旧的 ABORTED 当成本次失败，导致"failed→skip"空转；用时间戳 + goal_id 过滤解决；
- TF 兜底与状态通道会各触发一次 → 加 DWELL 期间的状态守卫；
- 目标发布后若 Nav2 不接（busy/无路径），原来要等 `goal_timeout`（40 s）→ 增加 `accept_timeout`（6 s）快速失败。

**实车验证**：3 点循环（`wait:1.0`/`wait:1.0`/无），45 秒跑完 3 个完整循环；后续用 `a_wp_start.csv`（3 点，SLAM 模式）实测成功。

### 4.3 `waypoint_editor`（RViz 插件）移植

- 来源：Gitee `codnavgation/cod_-rm2026_-navigation` 的 `waypoint_editor`（C++/RViz 插件，Apache-2.0）。
- 组成：`WaypointEditorTool`（`rviz_common::Tool` + `interactive_markers`，地图上点/拖航点、右键改 command）、`WaypointEditorPanel`（Load Map / Load WPs / Save WPs）。
- **适配**：
  - 去掉两个 nav2 action 桥接可执行（`waypoint_to_nav2`、`waypoint_through_nav2`），由本仓库的 `/goal_pose` 巡逻节点取代；
  - 去掉 `nav2_map_server` / `nav2_lifecycle_manager` 依赖（我们用 SLAM，不起 map_server）；
  - launch 只起 `rviz2`。
- **验证**：Jetson Humble 编译 1 分 31 秒通过；`ldd` 无缺失库；`.so` 里有 `class_loader::impl::MetaObject<waypoint_editor::WaypointEditorTool/Panel, ...>` 注册符号；ament 插件索引 `rviz_common__pluginlib__plugin/waypoint_editor` 存在。
- **RViz 集成**：`nav2_default_view.rviz` 加 `WaypointEditorPanel` 面板 + `WaypointEditorTool` 工具；显示项改为 `waypoint_line`(Marker) + `interactive_marker_server/update`(InteractiveMarkers)。

### 4.4 关于"面板里的 Waypoint / Nav Through Poses 模式"

RViz `Navigation 2` 面板里那个按钮走的是 `navigate_through_poses`（一次规划穿过所有点的连续路径、中途不停），**与我们用 `/goal_pose` 逐点的方案不同**。当时它报：

```
Compute path through poses requested a plan with no viapoint poses, returning
[navigate_through_poses] Aborting handle ... Goal failed
```

原因是它用的是**面板自己的 pose 队列**（与 Waypoint Editor 的 CSV 无关），空队列直接 abort。
→ 结论：**不要用面板那个模式**，用 Waypoint Editor 存 CSV + `pb2025_waypoint_patrol`。

---

## 5. 地图模式排障（**已放弃**，仅存档）

`slam:=False` 分支 = `map_server + small_gicp_relocalization`（**没有 AMCL 配置**）。

### 5.1 地图保存失败

`ros2 run nav2_map_server map_saver_cli -f ~/maps/a304` → `Magick: Unable to open file`。
**根因**：`~/maps` 目录不存在（`map_saver_cli` 不建父目录）。`mkdir -p ~/maps` 后成功。

### 5.2 地图模式 TF 全都是错

`TF lookup failed: base_footprint does not exist`（`loam_interface` / `small_gicp` 反复重试）。
**根因**：只跑了 `ros2 launch ... slam:=False`，**缺少**静态 TF（`base_footprint→gimbal_yaw→front_mid360`）、串口驱动、IMU 中继——这些在 `start_nav.sh` 里。
**处理**：新建 `~/start_nav_map.sh`（= start_nav.sh 全套 + `slam:=False map:=… prior_pcd_file:=…`）。

### 5.3 small_gicp 不收敛 / 定位错误

- 参数调松（leaf 0.2/0.1、`max_dist_sq` 9.0）→ **收敛率从 82% 恶化到 100% 失败**，已恢复基线（0.1/0.05/3.0）。
- 真实原因：**ICP 需要初始位姿**。`result_t_` 初始为单位阵，机器人不在"原点附近"时不收敛；`init_pose` 参数或 RViz 的 **2D Pose Estimate** 可以给初值。
- **实测 2D Pose Estimate 有效**：发"当前位姿 +0.5 m" → `map→odom` 立即变化 0.525 m、`map→base` 变化 0.481 m。
- 长走廊误匹配：GICP 稳定跳到 `(-2.1, 1.4)` 假位置；用独立的 2D 扫描匹配打分验证——该位置得分仅 **0.116**（几乎不贴墙），而原点 (0,0) 得分 **0.46**。
- 临时加"修正门限"（`max_translation_correction: 0.5 m` / `max_rotation_correction: 0.17 rad`）后，129 次 2.7 m 的跳飞被拒绝，定位回到原点附近（`x=0.002, y=0.25, yaw=-0.3°`）。
- **按用户决定已回滚**该门限改动（`small_gicp_relocalization` 是 git 子模块，回滚要进子模块 `git checkout --` 再重编译）。

### 5.4 编译坑

`small_gicp_relocalization` 用 `FetchContent` 从 GitHub 拉 `koide3/small_gicp`（`GIT_TAG master`），**每次构建都会联网检查更新**，断网就报 `small_gicp-populate ... 错误 1`。
离线构建：

```bash
colcon build --packages-select small_gicp_relocalization --symlink-install \
  --cmake-args -DFETCHCONTENT_FULLY_DISCONNECTED=ON
```

---

## 6. 结论与决策（重要）

### 6.1 比赛规则不允许赛前建图 → 用 SLAM 边建边导航

RM 规则不允许赛前建图，因此实际比赛只能用 `bash ~/start_nav.sh`（`slam:=True`）**边建图边导航**。

**这反而是最省心的路线**，因为它完全绕开了：
- 2D 地图保存与 PCD 先验点云；
- small_gicp 的初值/收敛/走廊误匹配问题；
- 地图与点云坐标系不配套的问题。

### 6.2 为什么"预写航点"能复用

> slam_toolbox 启动时 `map→odom` 为单位阵，**`map` 坐标系原点 = 机器人启动那一刻的位姿**。

所以只要每次**从同一位置、同一朝向**启动，预先写好的 map 坐标航点即可直接使用（误差只来自 SLAM 漂移）。

**前提条件**：
1. 起点固定（位置 + 朝向，建议地面做标记）；
2. 航点必须在**已建图区域**内，否则报 `outside map bounds`；
3. 建议先把场地走一遍再巡逻，或按"由近到远"编排航点让地图逐步扩大；
4. 长时间巡逻 SLAM 会累积漂移，航点不宜过多。

**实测**：`config/a_wp_start.csv`（3 点）在 SLAM 模式下巡逻成功。

### 6.3 已放弃的方案

| 方案 | 放弃原因 |
|---|---|
| 固件注入式/经典小陀螺 + 云台钉世界角 | 实车效果不佳；云台行为不可控；GYRO 模式会挂死固件 |
| 地图模式（map_server + small_gicp） | 规则不允许赛前建图；配准难以稳定 |
| 给 small_gicp 加修正门限 | 属于地图模式的补丁，随地图模式一起回滚 |

---

## 7. 改动清单（按仓库）

### 7.1 `sentry_ctrl`（固件，Windows 本地仓库）

| 提交 | 内容 | 状态 |
|---|---|---|
| `cbc1bf8` | 云台 USB 分支改为编码器相对角（ENCODE） | 已烧录 |
| `de8798f` / `c2428f2` / `9714a49` | 小陀螺相关（mode 2 / mode 3 / 遥控优先修复） | **已回退**（`60263e2`） |
| `60263e2` | 回退小陀螺三个文件到 `f4ce277` | 当前状态 |
| `f4ce277` | handoff.md（导航结论与踩坑） | 已推送 |

烧录流程（DAP-Link）：
```bash
"D:\keil5\C51\UV4\UV4.exe" -b "E:\RM\sentry_ctrl\MDK-ARM\standard_tpye_c.uvprojx" -j0 -o build.log
"C:\OpenOCD-20260302-0.12.0\bin\openocd.exe" -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
  -c "adapter speed 1000" -c "program {E:/RM/sentry_ctrl/MDK-ARM/standard_tpye_c/standard_tpye_c.hex} verify reset exit"
```

### 7.2 `standard_robot_pp_ros2_kaiwu`（驱动）

| 提交 | 内容 |
|---|---|
| `b3fe614` | 时间戳有效性修复（gimbal-only 控制也要非零 ts） |
| `feceb3a` | 新增 `companion_packages/`（`sentry_robot_comm` / `sentry_robot_interfaces` / `sentry_keyboard_teleop`） |
| `0ca07d0` | 新增 `imu_frame_rotator`（IMU 旋到 base 系） |
| `a4a893e` | `cmd_mode_request` → `tracking` 字节（小陀螺用，现未用） |
| `a6178e0` / `27573d5` | `start_nav.sh` / `stop_nav.sh` |

### 7.3 `pb2025_sentry_nav_kaiwu`（导航，`waypoint_test` 分支）

| 提交 | 内容 |
|---|---|
| `2f70392` | `main`：IMU 帧对齐 + point_lio 重力修正（`imu_topic`/`extrinsic_T`/`gravity`）+ Mid360s 配置 |
| `8035e91` | 新增 `pb2025_waypoint_patrol`（`/goal_pose` 巡逻） |
| `ce14bb9` | 移植 `waypoint_editor` + RViz 配置集成 |
| `f42b292` | `config/a_wp_start.csv` + 巡逻节点健壮性 + `sensor_scan_generation` 同步队列/yaw_offset + 限速调参 + README |

### 7.4 Jetson 本地文件（不在仓库里）

| 文件 | 作用 |
|---|---|
| `~/start_nav.sh` | SLAM 模式一键启动（驱动 + 静态 TF + IMU 中继 + nav2） |
| `~/start_nav_map.sh` | 地图模式启动（`slam:=False` + map + prior pcd），当前不使用 |
| `~/stop_nav.sh` | 停止并清理 |
| `/home/paimiomio/fastdds_udp_only.xml` | 禁用 Fast-DDS 共享内存（关键修复） |
| `~/maps/a304*.{yaml,pgm,pcd}` | 地图模式试验产物，当前不使用 |

---

## 8. 踩坑速查表

| 现象 | 根因 | 处理 |
|---|---|---|
| 规划全 ABORTED、地图几百格 | IMU 与点云坐标系不一致；`gravity` 是旧标定值 | `imu_frame_rotator` + `gravity=[0,0,-9.81]` |
| `odom→base` 倾斜 30~40° | 同上（`acos(0.8384)=33°`） | 同上 |
| RViz 发 goal 失败、costmap `map malformed` | Fast-DDS SHM 损坏 1 MB 消息 | 仅 UDP 的 Fast-DDS profile + 清 `/dev/shm` |
| TF 树断、`base_footprint` 不存在 | `sensor_scan_generation` 同步队列太小（100 条）配不上 625 Hz/5 Hz | 队列 → 8000 |
| 位姿跳变、`imu loop back` | IMU 时间戳回退 | 中继节点强制单调时间戳 |
| CPU 打满、地图不涨 | 多套栈并存（launch 带 respawn） | `pkill -9 -f "ros2 launch"` + `use_respawn:=False` |
| `Open serial port failed` / `CRC8 error` | 烧录后 USB 重新枚举（ACM0↔ACM1） | `device_name` 跟随实际 `/dev/ttyACM*` |
| 巡逻"failed→skip"空转 | `GoalStatusArray` 残留历史 ABORTED | 时间戳 + goal_id 过滤 |
| 巡逻目标迟迟不动 | Nav2 拒绝/忙 | `accept_timeout` 快速失败 + retry |
| 地图模式 TF 全错 | 只跑 nav launch，缺静态 TF/驱动 | 用 `start_nav_map.sh` |
| `map_saver_cli` 保存失败 | `~/maps` 目录不存在 | `mkdir -p ~/maps` |
| small_gicp 定位 2~3 m 偏移 | 长走廊 ICP 误匹配 | 地图模式已放弃；如需再用要加修正门限或改 AMCL |
| 编译 `small_gicp` 失败（populate） | FetchContent 联网更新 | `-DFETCHCONTENT_FULLY_DISCONNECTED=ON` |
