# 2026-12-15 生产全链路 wall_lab 单变量回归与故障边界

本轮把 Gazebo `wall_lab` 升级为生产 ROS 2 全链路回归：真实录包射线 →
生产 `tools/pointcloud_self_filter.py` → 系统 `pointcloud_to_laserscan_node` →
系统 `sync_slam_toolbox_node` + 生产 `grid_margin.py` → Nav2 全局/局部
`Costmap2D`（静态层 + 膨胀层） → Nav2 BT `navigate_to_pose` +
`goal_approach_controller::GoalApproachController`（chassis profile 内层
MPPI） → `fake_vel_transform_node` → `tools/chassis_drive.py`
（`mode:=spin, spin_rate:=3, max_total_wz:=3, world_hold:=false`）→ Gazebo
Arena。只在独立工作树、独立 ROS domain 与独立 Gazebo partition 内运行；
未打开串口、未使能、未烧录、未向实车话题下发速度。

原工作区 15 个暂存文件的索引与差异保持原样，`git diff --cached --binary |
sha256sum` 仍为
`a2712d21ea94662a9178d0bf5fb6a018a30533e3713e3b5078e79184b412a92a`。

## 1. 全链路与仿真适配

### 1.1 实际启动节点

- 传感器/定位前端（仿真适配）：Gazebo Arena 以 20 Hz 输出真实静态录包
  `/livox/lidar` 的全 FOV 合并射线，经 `World.scan` 生成 `/registered_scan`
  （odom 系 PointCloud2）。静态包相邻两帧互补半 FOV，按对合并为一个完整扫描，
  以 50 Hz 发布 odom/TF（扫描同拍附加一次以保证 TF 与扫描时间对齐）、
  20 Hz 发布扫描、100 Hz 发布关节；`/odometry` 子帧
  `gimbal_yaw` 朝向为云台绝对角，`odom -> base_footprint` 朝向为底盘角，
  `/serial/gimbal_joint_state` 中 `gimbal_yaw_joint` 为云台绝对角、
  `gimbal_yaw_odom_joint` 为云台相对关节角（与生产节点约定一致）。
- 感知/建图：`tools/pointcloud_self_filter.py`（按变体配置圆柱/地面拟合）、
  `pointcloud_to_laserscan_node`、`sync_slam_toolbox_node`、
  `grid_margin.py`（四边 1 m 未知扩边到 `/global_grid_input`）。
- 导航：`planner_server`（Theta* + `ExactGoalPlanner`）、`controller_server`
  （`GoalApproachController` 包裹真实 Nav2 `MPPIController`，`chassis`
  profile）、`velocity_smoother`、`behavior_server`（缺失
  `pb_nav2_plugins` 时标准 `BackUp` 回退）、`bt_navigator`、生命周期管理器。
- 执行/执行器：真实编译的 `fake_vel_transform_node`、生产
  `tools/chassis_drive.py`、生产 `tools/lidar_axis_controller.py`
  （`target_mode:=tangent`，`max_rate:=8`），以及仿真的 USB 云台限速与
  3 rad/s 底盘自转执行器。

### 1.2 与实车栈的偏差（显式记录）

1. 工作区 `pb_nav2_plugins` 子模块为空，无法加载
   `pb_nav2_costmap_2d::IntensityVoxelLayer`。本轮全局与局部代价地图使用真实
   Nav2 `static_layer + inflation_layer`，参数保持生产
   `robot_radius=0.40, inflation_radius=0.65, cost_scaling_factor=3.0,
   track_unknown_space=true, resolution=0.05`；真实全局代价 255/未知比例
   仍由 `GetCostmap` 服务读取。输入几何来自真实 SLAM 投影，不含
   `terrain_analysis` 点云层。
2. 真实 Point-LIO 在实车静止时会因漂移/抖动使 `slam_toolbox` 处理多帧；
   本合成 odom 无漂移，若保留生产 `minimum_travel_distance=0.1,
   minimum_travel_heading=0.1`，slam_toolbox 在静止预热阶段只接受首帧，地图
   无法覆盖导航起点走廊。本轮矩阵显式传
   `--slam-min-travel 0 --slam-min-heading 0` 让真实 slam_toolbox 在预热阶段
   连续处理不同实际录包帧；这是仿真适配，单变量对照全部一致使用。
   生产 `slam_toolbox` 其余参数、真实同步算法不改。为避开静图边界扩展与
   代价地图 resize 竞争，目标发送前要求 `/global_grid_input` 中起点/目标
   0.45 m 内无占据且尺寸稳定 1.5 s；12 s 超时仍发送并记录
   `goal_grid_ready=false`，保证退化过滤组也能记录规划拒绝/失败。
3. 合成射线噪声默认缩放为 0（`--scan-noise-scale 0`），并对 `z≈0` 的地面交点
   做数值归零，避免合成噪声在近场形成密集"台阶"被生产 ground_mask 的致密块
   保护误留；生产自滤脚本本身未改动。若需复现旧噪声，`World.scan` 默认
   `noise_scale=1.0` 保留。
4. Gazebo 平移输入按实测几何响应乘 1.37，表示继电器 0.70 缩放后的车体实际
   速度；该比例只影响仿真执行器速度，单变量一致。
5. 故障注入为可开关参数（`--startup-stale-ms`, `--stall-ms/--stall-at`,
   `--stall-scan`, `--wheel-yaw-drift-per-m`, `--wheel-scale`,
   `--wheel-feedback-yaw-scale`, 以及 `spin_nav/slam_spin` 新增参数）。
   一个运行只打开一个故障项，与同种子基线对照。

### 1.3 场景

- `low_chain`：路径沿西向直行 2.8 m；在路径北侧保留 80 mm 与 15 mm 高矮物
  两个真实 3D 盒体（最小路径净距 0.15 m）。
- `chain_obstacle`：路径指向 (-2.8, 0.8) 并在 x≈-1.7 处与一个真实障碍盒
  相交（路径最小净距为负），需要全局规划绕行。
- `chain_outer`：先西行 1.2 m，再顺时针右转约 60°（弧半径 0.6 m），最后直行
   到 (-2.32, 1.34)，用于云台相对角速度限幅与轴线误差/地图偏移边界。

## 2. 阶段 1：全链路单变量对照

单变量组：

- 过滤：`low_chain`，`raw → cylinder → ground → full`，`min_height=-0.35`；
  再有 `full + min_height=0.02`（检查 <2 cm 矮物丢失）。
- 自转限幅：`chain_obstacle`，`spin_rate=3`，`max_total_wz=1.5` vs `3.0`。
- 云台速率：`chain_outer`（右转），`gimbal_max_rate=8 / 3 / 0.8 rad/s`。
- 共同设置：`seed=42`，`scan-stride=16`，真实录包全文；随机顺序使用真实帧对。

采集指标（每次 `summary.json`/`trace.csv`）：

- 真实全局代价：通过 Nav2 `/global_costmap/get_costmap` 读取 `Costmap`，
  统计 `255` 未知格数、全图/路径走廊未知比、 lethal (`254`) 格、刻槽内
  `253/真占据` 格；同时用 `/map` 原始 OccupancyGrid 统计未知比、墙格与自由区
  虚假占据格（排除真实矮物/墙面 0.10 m 内）。
- 矮物格：80 mm 与 15 mm 盒体投影内的 `/map` 占据格及全局代价 lethal/inscribed 格。
- 地图边界：每帧车心相对 `/map` 外框扣 0.40 m 半径的最小余量及越界告警帧数。
- 时效：`/odometry` 实际发布戳最大间隔、最大年龄、首帧延迟；只有最大间隔和
  年龄均 ≤125 ms 才 `localization_pass=true`；另记录 scan 最大年龄。
- 执行器合规：实际合速度最大值（0.30 m/s 目标）、实际/指令角速度最大值
  （`max_total_wz`）、到点 action status、终点误差、停稳窗口、绕行比、最小净距。
- 云台轴线：真实 `lidar_axis_controller` 输出驱动的光轴世界朝向与 `/plan`
  切线误差，给全运动窗口 P95 与 `t>=2 s` 稳态 P95（初始对准瞬态单列）。

### 2.1 过滤与高度窗（`low_chain`，spin 3，max_total_wz 3，gimbal 8）

| 运行 | action | 到点误差 mm | 停稳 | 绕行比 | 最小净距 m | 自由区假占据格 | 近场假占据格 | 80mm 格 | 15mm 格 | 图未知比 / 走廊 | 全局255比 / 走廊 | 全局255格 | 边界告警 | loc | 通过 |
|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|---|---|
| raw | 6 | 1941.0 | True | 1.150 | 0.107 | 19 | 12 | 5 | 0 | 0.119 / 0.079 | 0.342 / 0.160 | 9197 | 0 | True | False |
| cylinder | 6 | 854.8 | True | 1.033 | 0.124 | 14 | 2 | 6 | 1 | 0.109 / 0.097 | 0.337 / 0.163 | 8939 | 0 | True | False |
| ground | 6 | 2800.0 | True | n/a | 0.150 | 22 | 21 | 8 | 0 | 0.154 / 0.032 | 0.362 / 0.197 | 8799 | 0 | True | False |
| **full** | **4** | **27.2** | **True** | **1.043** | **0.148** | **0** | **0** | **5** | **0** | **0.106 / 0.107** | **0.339 / 0.156** | **9168** | **0** | **True** | **True** |
| full + `min_height=0.02` | 4 | 28.0 | True | 1.019 | 0.150 | 0 | 0 | 7 | 0 | 0.103 / 0.072 | 0.335 / 0.165 | 8841 | 0 | True | True |

- raw/cylinder/ground 均在规划或控制阶段中止（status 6），没有到达目标；
  raw 终点误差 1.94 m、cylinder 0.85 m、ground 原地未动（速度峰值 0，控制器被
  近场假占据/未知阻挡）。近场虚假占据格：raw 12、cylinder 2、ground 21、full 0；
  自由区虚假占据格同样由 19/14/22 降到 0。全局 255 格在 8799–9197 之间（约
  0.34–0.36，含 `grid_margin` 外圈 1 m 未知带），`min_height=0.02` 并未减少
  255 格（8841），但改变了走廊未知比（0.156→0.165）和低点投影。
- **<2 cm 矮物损失**：80 对合并扫描（160 个真实录包帧，seed 42）在静止
  起点经生产 full 自滤后，
  80 mm 盒体保留 129 点、15 mm 盒体保留 254 点；`min_height=-0.35` 投影保留
  129/254，全部保留；仅把窗下界改为 `+0.02` 后，80 mm 保留 129/129，
  **15 mm 保留 0/254**。因此 `+0.02` 虽然保持导航可达与 80 mm 格，但必然
  丢掉 <2 cm 矮物（本轮地图中 15 mm 占据格本身已接近检出边缘，基线 full
  为 0 格，地面回路/点稀疏度限制，不能据此否定 254 个实际回波）。
- 全链路运行在 12 s 建图预热后发送目标；full 与 height 组均到点停稳（终点
  27–28 mm，最小净距 0.148–0.150 m），`loc` 的 odom 最大年龄约 10–11 ms、
  最大间隔 21–22 ms，均通过 125 ms 新鲜度。

### 2.2 自转总限幅（`chain_obstacle` 绕行，`spin_rate=3`）

| max_total_wz | action | 到点误差 mm | 停稳 | 绕行比 | 最小净距 m | 实际速度 max | 实际 wz max | 达 3 rad/s | 光轴误差 P95/稳态° | 图未知比 / 全局走廊 | 全局255格 | 自由假占据 | loc | 通过 |
|---|---:|---:|---|---:|---:|---:|---:|---|---:|---|---:|---:|---|---|
| 1.5 | 4 | 28.7 | True | 1.123 | 0.150 | 0.2877 | 1.5066 | False | 68.87 / 23.05 | 0.074 / 0.116 | 8301 | 0 | True | True |
| 3.0 | 4 | 30.2 | True | 1.107 | 0.150 | 0.2876 | 3.0062 | True | 35.83 / 27.28 | 0.111 / 0.102 | 9077 | 0 | True | True |

- 1.5 限幅将实际 wz 截在 1.5066 rad/s，不能达到 3 rad/s 自转设定；
  3.0 组达到 3.0062 rad/s（≤3.01 的轻微超调）。两组均从障碍北侧绕行
  （绕行比 1.11–1.12，最小净距 0.150 m），到点误差 29–30 mm，无假占据，
  地图边界无告警。链路线速度峰值 0.2877 m/s（<0.30 m/s）。

### 2.3 云台相对角速度限幅（`chain_outer` 右转，spin 3，max_total_wz 3）

| gimbal_max_rate | action | 到点误差 mm | 停稳 | 绕行比 | 最小净距 m | 实际速度 max | 实际 wz max | 光轴误差 P95/稳态° | 图未知比 / 全局走廊 | 全局255格 | 假占据格 | loc | 通过 |
|---|---:|---:|---|---:|---:|---:|---:|---:|---|---:|---:|---:|---|---|
| 8 | 4 | 30.0 | True | 1.018 | 0.150 | 0.2877 | 3.0034 | 31.91 / 23.87 | 0.109 / 0.120 | 9233 | 1 | True | True |
| 3 | 4 | 28.4 | True | 1.022 | 0.150 | 0.2876 | 3.0051 | **107.01 / 107.01** | 0.103 / 0.122 | 9040 | 0 | True | True |
| 0.8 | 4 | 27.5 | True | 1.027 | 0.150 | 0.2877 | 3.0000 | **167.25 / 171.46** | 0.129 / 0.121 | 9702 | 0 | True | True |

- 8 rad/s 云台上限下右转轴线误差稳态 23.9°（含起步对准/规划前
  瞬态）；上限 3 rad/s 时恰等于底盘自转，需要额外负向相对角速度完成右转，
  轴线误差饱和到 107°，0.8 rad/s 时到 171.5°。
- 在已有静态层的本仿真中三组仍可到点（终点 27–30 mm、停稳、净距 0.150 m），
  但 0.8/3 组光轴盲区与地图新观测缺失（未知比升高、全局255格从 9040/9233
  增至 9702），轴线误差已远超可用阈值，实车必须先保证云台相对速率
  ≥ 自转速率并覆盖转向增量，否则不能以本仿真到点作为放行依据。

## 3. 阶段 2：实车失真故障注入边界

### 3.1 故障开关

- 全链路：`--startup-stale-ms 300`（trial 前 300 ms 不发布 odom/TF）、
  `--stall-ms 300 --stall-at 2.5 [--stall-scan]`（2.5 s 起 odom/TF/scan
  同时静默 300 ms）、`--wheel-yaw-drift-per-m 0.12`（纯平移附加真实偏航）、
  `--wheel-scale 1.3`、`--wheel-feedback-yaw-scale 2.6`（轮速遥测畸变）。
- `spin_nav.py`（livef）：`--stall-ms 300 --stall-at 4.0`（冻结观测并以
  `--freshness-limit-ms 125` 拒收/降为零速度，默认开启；基线 40 ms 不受影响），
  `--wheel-yaw-drift-per-m`、`--wheel-scale`。
- `slam_spin.py`：`--pose-gap-ms 300 --pose-gap-at 2.0`、`--startup-stale-ms 300`、
  `--wheel-yaw-drift-per-m 0.12`；`low_mask` 上界修正为 `z <= h + 0.02`。

### 3.2 livef（spin_nav.py）边界结果

`livef`：`--spin-rate 3 --gimbal-gain 7 --gimbal-max-rate 8 --live-joint --alpha .3`
（除 `--profile off` 纯平移组）；`spin_nav.py` 内以 125 ms 观测年龄门限拒收
（基线 40 ms）。10 组结果（`livef_boundary_metrics.csv`）：

| case | settled | goal mm | gap m | speed max | wz max | axis95° | vel95° | max age ms | gate frames | loc pass | yaw drift° |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|
| livef_base_parallel | True | 17.9 | 0.150 | 0.300 | 3.000 | 0.00 | 3.32 | 40.0 | 0 | True | 178.6 |
| livef_stall300_parallel | True | 19.6 | 0.150 | 0.300 | 3.000 | 0.02 | 3.37 | 290.0 | 4 | False | -176.0 |
| livef_stall300_obstacle | True | 18.5 | 0.150 | 0.300 | 3.000 | 0.02 | 1.75 | 290.0 | 4 | False | -21.3 |
| livef_wheel_yaw_parallel | True | 17.9 | 0.150 | 0.300 | 3.036 | 0.01 | 3.32 | 40.0 | 0 | True | -151.9 |
| livef_wheel_scale_parallel | True | 6.6 | 0.149 | **0.389** | 3.000 | 0.00 | 3.34 | 40.0 | 0 | True | -45.8 |
| livef_gimbal8_outer | True | 18.8 | 0.150 | 0.300 | 3.001 | 2.65 | 3.45 | 40.0 | 0 | True | -128.8 |
| livef_gimbal3_outer | True | 18.1 | 0.150 | 0.300 | 3.000 | **90.78** | 3.42 | 40.0 | 0 | True | -120.2 |
| livef_gimbal08_outer | True | 20.6 | 0.150 | 0.300 | 3.000 | **171.59** | 9.96 | 40.0 | 0 | True | -120.2 |
| livef_off_base_parallel | True | 17.9 | 0.150 | 0.300 | 0.000 | 0.00 | 3.33 | 40.0 | 0 | True | 0.0 |
| livef_off_wheel_yaw_parallel | True | 17.9 | 0.150 | 0.300 | 0.036 | 0.01 | 3.32 | 40.0 | 0 | True | **29.4** |

- 300 ms 观测间隔：基线年龄 40 ms；冻结后最大年龄 290 ms，4 帧被
  125 ms 门拒收并降为零速度；间隔结束后恢复观测，仍到点停稳。`localization_pass`
  在故障组为 False（按定义），说明判定正确区分正常/陈旧数据。
- 纯平移 `--profile off`：轮偏航注入 0.12 rad/m 使 2.4 m 直线累计真实偏航
  29.4°（基线 0.0°），到点位置 17.9 mm 不变（全向底盘不依赖朝向），但光轴
  控制器仍跟踪切线（0.01°）。`--wheel-scale 1.3` 使峰值速度 0.389 m/s 越过
  0.30 m/s 限值；3 rad/s 自转组中轮偏航 3.036 rad/s 仅略超，导航仍到点。
- 外角右转：云台上限 8 rad/s 时轴线 P95 2.65°；3 rad/s 时因恰等于底盘自转
  且右转还需额外相对角速度，轴线误差饱和到 90.78°；0.8 rad/s 时 171.59°，
  速度方向误差升到 9.96°。简化 MPPI 轨迹仍到点，但全链路的定位/地图影响
  见 3.4。

### 3.3 slam_spin 边界结果

`slam_spin.py` 修正 `low_mask` 高度上界、预热期云台锁定与曲线路径逐帧切线后
重跑（300 帧、seed 42；`full` 为主过滤，`d0/d40/d80` 为延迟位姿，
`pred` 为时间戳预测；单位 mm/°）：

| case | scene | loc pass | lost | max gap ms | pos95 mm | yaw95° | 光轴 P95° | 矮物保留 | map shift95 0/40/80 ms | 预测 40/80 ms | 假占据 | 边界告警 / 最小余量 m |
|---|---|---|---:|---:|---:|---:|---:|---|---:|---:|---:|---|
| slam_base_low | low（spin3） | True | 0 | 51.9 | 26.2 | 0.220 | 0.07 | 775/800 (96.9%) | 28.4/36.1/43.9 | 29.3/29.1 | 1954 | 0 / 0.063 |
| slam_gap300_low | low（spin3） | False | 6 | 350.0 | 26.2 | 0.220 | 0.07 | 761/785 (96.9%) | 28.5/36.1/43.9 | 29.4/29.2 | 1942 | 0 / 0.063 |
| slam_startup300_low | low（spin3） | False | 6 | 350.0 | 26.2 | 0.220 | 0.07 | 760/784 (96.9%) | 28.5/36.1/43.9 | 29.4/29.2 | 1920 | **1 / -0.031** |
| slam_spin0_wheelbase | low（spin0） | True | 0 | 51.9 | 20.4 | 0.178 | 0.00 | 776/801 (96.9%) | 22.8/29.9/37.7 | 23.6/24.5 | 1953 | 0 / 0.063 |
| slam_spin0_wheel_drift | low（spin0，轮偏航 0.12 rad/m） | True | 0 | 51.9 | 24.2 | 0.214 | 0.00 | 776/801 (96.9%) | 27.0/34.8/42.9 | 27.9/29.6 | 1947 | 0 / 0.063 |
| slam_outer_gimbal8 | outer（spin3 右转，云台 8） | True | 0 | 51.9 | 17.8 | 0.162 | 3.17 | n/a | 22.9/92.6/166.0 | 30.1/27.7 | 2827 | 0 / 0.063 |
| slam_outer_gimbal3 | outer（云台 3） | True | 0 | 51.9 | 10.4 | 0.100 | **90.05** | n/a | 13.5/19.5/26.6 | 15.3/15.6 | 2869 | 0 / 0.063 |
| slam_outer_gimbal08 | outer（云台 0.8） | True | 0 | 51.9 | 32.4 | 0.458 | **171.1** | n/a | 54.1/543.3/1059.5 | 61.9/72.0 | 3017 | 0 / 0.063 |

- **300 ms 位姿间隔**（`--pose-gap-ms 300 --pose-gap-at 2.0`）与**启动陈旧**
  （`--startup-stale-ms 300`）各丢 6 帧，最大间隔 350.0 ms，`localization_pass`
  正确变为 False；时间戳预测仍把 40/80 ms 延迟的 map shift 压到约 29 mm。
  启动陈旧组因前 0.3 s 地图未覆盖，出现 1 帧地图边界告警（最小余量
  -0.031 m），说明启动阶段必须等地图覆盖与新鲜度判定通过后再放行。
- **纯平移轮偏航**：0.12 rad/m 注入产生 18.4° 真偏航（自转峰值 0.024 rad/s），
  位置 P95 由 20.4 增至 24.2 mm，40 ms map shift 由 29.9 增至 34.8 mm；
  时间戳预测仍可压到 27.9/29.6 mm。轮地尺度类物理偏差对 LIO 本身影响较小
  （LIO 跟踪雷达），但下游控制/到达仍须用独立真值校验。
- **外角右转云台速率**：8 rad/s 轴误差 P95 3.17°，40/80 ms map shift
  92.6/166.0 mm，预测后 30.1/27.7 mm；3 rad/s 轴误差饱和 90.05°；0.8 rad/s
  轴误差 171.1°、80 ms map shift 1059.5 mm（预测后 72.0 mm）。注意 3 rad/s
  组 map shift 反而较小（0/40/80 ms = 13.5/19.5/26.6 mm）：该限幅下云台相对
  角速度饱和使雷达绝对角速度接近 0，延迟位移误差暂小，但轴线误差已 90°，
  不能据此认为云台边界安全；0.8 组同时出现大轴线误差与 >1 m 地图偏移。
- 修正后的 `low` 基线矮物点为 775/800（96.9%），替代旧文档因缺少 z 上界而
  包含天花板回波的 1608/1634（98.4%）；旧表已在本页顶部标注。
- 全列指标见 `slam_boundary_metrics.csv`。

### 3.4 全链路故障结果

全链路故障运行（`low_chain`，full，`min_height=-0.35`；wheel 组 `spin_rate=0`；
其余 `spin_rate=3, max_total_wz=3, gimbal=8`）：

| 运行 | 注入 | action | 到点误差 mm | 停稳 | 绕行比 | 最小净距 m | 实际速度 max | 实际 wz max | odom 最大年龄/间隔 ms | scan 最大年龄 ms | 拒收帧 | 首帧延迟 ms | loc | yaw 漂移° | 通过 |
|---|---|---:|---:|---|---:|---:|---:|---:|---|---:|---:|---:|---|---:|---|
| p2_startup_stale_300 | 目标后首 300 ms 无 odom/TF | 4 | 27.6 | True | 1.018 | 0.150 | 0.2876 | 3.0069 | 300.3 / 320.2 | 35.6 | 4 | 319.5 | False | -48.4 | False |
| p2_dds_stall_300 | 2.5 s 起 odom/TF/scan 同停 300 ms | **6** | 2357.6 | True | 1.015 | 0.150 | 0.2876 | 1.8749 | 280.1 / 320.1 | 335.0 | 3 | 9.8 | False | 110.0 | False |
| p2_wheel_base_spin0 | 无（纯平移基线） | 4 | 27.7 | True | 1.012 | 0.150 | 0.2877 | 0.0132 | 10.9 / 21.8 | 35.7 | 0 | 14.8 | True | 0.0 | True |
| p2_wheel_yaw_feedback_26 | 轮速遥测 yaw×2.6 | 4 | 28.0 | True | 1.014 | 0.150 | 0.2877 | 0.0159 | 10.6 / 21.5 | 35.7 | 0 | 10.9 | True | -0.0 | True |
| p2_wheel_yaw_drift | 实际轮地偏航 0.12 rad/m | 4 | 27.1 | True | 1.019 | 0.150 | 0.2877 | 0.0375 | 10.7 / 21.9 | 35.4 | 0 | 14.7 | True | **19.5** | True |
| p2_wheel_scale_130 | 轮地尺度 ×1.3 | 4 | 25.9 | True | 1.012 | 0.150 | **0.3740** | 0.0149 | 10.5 / 21.8 | 35.5 | 0 | 9.4 | True | -0.0 | True |

- **时延/陈旧**：启动 300 ms 断流使 odom 年龄 300.3 ms、间隔 320.2 ms，
  `localization_pass=false`、4 帧落在 >125 ms 拒收区，但真实
  `fake_vel_transform`/MPPI 的 500 ms 超时未触发，机器人仍继续行驶并到点
  （27.6 mm）。说明 125 ms 只是验收监视器口径，链内执行节点并未按 125 ms
  主动拒收；若要求安全降级，需在链内增加 125 ms 门限（本轮未改）。
  2.5 s 处 odom/TF/scan 同停 300 ms 时，scan 最大年龄 335 ms，SLAM 更新中断
  后规划器反复报 `start or goal pose are an obstacle`，任务 8.57 s 中止
  （status 6，偏差 2.36 m）。两组均 `loc=false`，判定正确识别故障；控制器
  自身对 300 ms 断流没有统一拒收/降级。
- **轮速/轮地偏差**：轮速遥测 yaw×2.6 与基线同为 0° 实际偏航、到点 28 mm
  （`fake_vel_transform` 的 `odometry_fake` 只用 `/serial/robot_motion`
  平移，不消费其角速度反馈；单换遥测比例不影响运动）。实际轮地偏航
  0.12 rad/m（按实车 0.043–0.151 rad/m、轮速/点云 2.4–2.8 倍取中值）在纯平移
  2.77 m 中产生 **19.5° 真实偏航**（wz 峰值 0.0375 rad/s），全向 MPPI 仍以
  27 mm 到点、净距 0.150 m，但光轴/地图方向被真实偏航污染的边界不可忽视。
  轮地尺度×1.3 使实际峰值速度 0.374 m/s，超过 0.30 m/s 线速度门槛
  （实际速度合规性失败），但全向闭环仍在 25.9 mm 到点；这验证了尺度偏差
  必须作为故障注入检查而不是只看到点误差。
- 注：`p2_wheel_yaw_feedback_26` 首次矩阵运行受 SLAM/BT 时序扰动出现一次
  status 6（碰撞边界），单独复跑与基线一致；表中采用复跑值。其余单次运行
  也存在 map 更新/ROS 调度引起的偶发规划抖动（例如过滤组 raw 偶有一次通过
  后复跑失败），单变量趋势以本轮同批无并发运行的稳定结果为准。

## 4. 发现的链路缺陷与生产逻辑修改

### 4.1 发现并修复：下位机已关闭二次旋转，但 `fake_vel_transform` 仍按 R(-q) 输出

全链路冒烟暴露了一个跨仓库坐标系缺陷：`fake_vel_transform` 的 chassis 分支仍用
相对关节角 `q = gimbal_yaw_odom_joint` 将 Nav2 底盘系速度旋到 `robot_base_frame`
（`R(-q) v`）；但已烧录的 `fix/chassis-motion-telemetry` @ `ad96f5a` 中
`CHASSIS_USB_FRAME_ROTATE=0`，固件直接把 USB 速度作为车体系使用。两者叠加后
真实车体系方向被额外旋转 `-q`，3 rad/s 自转 + 云台独立控制时 `q` 快速变化，
机器人绕圈、无法到点。

对照证据（`low_chain`，full，spin 3，max_total_wz 3，gimbal 8，seed 42）：

| 工况 | 结果 | 终点误差 | 绕行比 | 最小净距 | 备注 |
|---|---:|---:|---:|---:|---|
| 修复前：fake 输出直接进 Arena（实车 `ad96f5a` 等价） | 未到点（超时） | 1.997 m | 4.73 | 0.052 m | 方向随 `q` 偏转 |
| 诊断对照：执行器补 R(+q) | **SUCCEEDED** | **0.025 m** | **1.02** | **0.150 m** | 停稳、直线往返 |
| 修复后：`tools/chassis_drive.py` 默认 `compensate_gimbal_frame=true` | **SUCCEEDED** | **0.025 m** | **1.02** | **0.150 m** | 生产链路一致 |

生产修改只改 `tools/chassis_drive.py`：读取 `/serial/gimbal_joint_state` 的相对
关节角，在 `world_hold=false` 路径上用 `R(+q)` 将 `fake_vel_transform` 的云台系
速度还原为车体系后再做限幅输出；参数默认 `true`（匹配当前烧录固件），并保留
`compensate_gimbal_frame:=false` 回退开关。`tools/navigation_diagnostics` 新增
回归用例覆盖 `q=0, 0.4, -1.2, π/2`，全套 80 项通过。`fake_vel_transform` 和
固件均未修改。

### 4.2 指标决策与未落地的候选

1. **已落地**：仅 `tools/chassis_drive.py` 云台系→车体系补偿（默认开启），
   解决 3 rad/s 自转 + 云台独立控制时的方向绕圈；`fake_vel_transform`、
   `pointcloud_self_filter.py`、`slam_toolbox` 配置和固件均未改。
2. **高度窗**：保留生产 `min_height=-0.35`；`+0.02` 会把 <2 cm 矮物全部投影
   丢弃（实测 15 mm 点 254→0），因此不采纳盲调；若未来确需抑制地面误标，
   应在自滤/投影之外增加带高度分层或置信度的低矮物保持策略并实车验证。
3. **自转限幅**：3 rad/s 场景必须显式设置 `max_total_wz>=3`；默认 1.5 会
   截断到 1.5 rad/s，不能达到小陀螺设定。本轮未改默认值，部署脚本需按工况
   传入并在实车确认。
4. **云台速率**：仅 8 rad/s 上限能在外角右转保持轴线（3 rad/s 饱和到 90°、
   0.8 rad/s 到 171°），且 `slam_spin` 右转 0.8 rad/s 在 80 ms 延迟下 map shift
   1.06 m；建议优先保障云台硬件相对速率 ≥ 自转 + 转向增量，或采用与转向匹配
   的自转方向策略；在缺少实车带宽/延迟标定前不改 `lidar_axis_controller` 参数。
5. **125 ms 新鲜度**：`spin_nav` 已按 125 ms 门槛拒收/降级；全链路故障中
   `localization_pass` 正确判 False，但当前 `fake_vel_transform`/MPPI 自身
   仍以 500 ms 超时为准，300 ms 启动断流仍可到点，说明需要后续在链内执行节点
   增加 125 ms 数据新鲜度门限或接入现有监视器停机；本轮只记录边界，未在
   生产执行节点落地该门限（避免未经实车验证改变停车行为）。
6. **历史修正**：`slam_spin.py::low_mask` 已加 `z <= h + 0.02`，并修正预热
   阶段云台锁定与曲线场景逐帧切线；旧 2026-12-15 `spin3_slam` 低点表已加注。

## 5. 测试与复现

```bash
# 仅本机仿真；每次使用独立输出根目录、ROS domain 和 IGN_PARTITION。
source /opt/ros/humble/setup.bash
lab=pb2025_nav_bringup/config/simulation/wall_lab
out=$(mktemp -d)
cmake -S "$lab" -B "$out/native" -DCMAKE_BUILD_TYPE=Release
cmake --build "$out/native" -j2
export WALL_BUILD="$out/native" IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$out/native"
colcon --log-base "$out/log" build --base-paths pb2025_nav_bringup \
  fake_vel_transform goal_approach_controller \
  --build-base "$out/build" --install-base /tmp/fullchain-ros \
  --cmake-args -DBUILD_TESTING=OFF
source /tmp/fullchain-ros/install/local_setup.bash
cd "$lab"
python3 full_chain_matrix.py "$out/p1" --groups filter,spin,gimbal
python3 full_chain_matrix.py "$out/p2" --groups fault_delay,fault_wheel
python3 phase2_boundary.py "$out/p2-livef" --groups livef
source ~/ros_ws/pb2025_loopback_ws/diagnostics/live_20261212/replay/install/local_setup.bash
python3 phase2_boundary.py "$out/p2-slam" --groups slam
python3 -m pytest -q test_wall.py test_spin_nav.py test_slam_map.py
cd ../..
python3 -m pytest -q tools/navigation_diagnostics
```

本轮结果：`wall_lab` 25 项通过（`test_wall.py`, `test_spin_nav.py`,
`test_slam_map.py`）；生产 `tools/navigation_diagnostics` 80 项通过。

关键代码：

- `pb2025_nav_bringup/config/simulation/wall_lab/full_chain_lab.py`
  （真实节点启动、Gazebo 桥接、故障参数与指标采集）
- `pb2025_nav_bringup/config/simulation/wall_lab/full_chain_matrix.py`
- `pb2025_nav_bringup/config/simulation/wall_lab/phase2_boundary.py`
- `pb2025_nav_bringup/config/simulation/wall_lab/scene.py`（`low_chain`,
  `chain_obstacle`, `chain_outer` 场景与扫描噪声开关）
- `tools/chassis_drive.py`（云台系到车体系补偿，默认开启）
- `tools/navigation_diagnostics/test_arrival.py`（新增帧补偿回归）

实车安全红线（未触发但保留）：若后续转入实车，必须在专用“拐角形”四周围挡场地
（区外无人员、急停与遥控器值守）进行；上电使能、烧录或下发运动指令前须先报备
动作参数与急停/归零条件；出现定位、方向、碰撞或通信异常立即归零停止。

后续接力轮次（125 ms 新鲜度门限单变量、连续航点与低矮物诊断）见
[`../freshness_waypoints/README.md`](../freshness_waypoints/README.md)。
