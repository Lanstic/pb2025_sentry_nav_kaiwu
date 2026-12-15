# 2026-12-15 接力轮：云台轴线阻尼 kd 与扫描角分辨率单变量对照

本轮接续 `fd0d8af`（125 ms 新鲜度门限与连续航点），继续只在本机 Gazebo/ROS 2
隔离环境做单变量验证；未打开串口、未使能、未烧录、未向实车话题发布速度。
原工作区 15 个暂存文件的索引与差异保持原样，`git diff --cached --binary |
sha256sum` 仍为
`a2712d21ea94662a9178d0bf5fb6a018a30533e3713e3b5078e79184b412a92a`。

## 1. 本轮起点与单变量设置

- 接手提交：上位机 `waypoint_test` @ `fd0d8af`，下位机
  `fix/chassis-motion-telemetry` @ `ad96f5a`（下位机本轮未改）。
- 继续沿用生产全链路：`pointcloud_self_filter(full)` →
  `pointcloud_to_laserscan` → `slam_toolbox + grid_margin` → 真实 Nav2 costmap/BT/
  GoalApproach(MPPI) → `fake_vel_transform` → `chassis_drive` → Gazebo Arena；
  `full`、`min_height=-0.35`、spin 3 rad/s、`max_total_wz=3`、云台相对上限 8 rad/s、
  `freshness_timeout=0.125`（仅作候选门限，由测试参数显式传入）。
- 指标补充：在原 `gimbal_axis_error95_steady_deg`（`t>=2 s` 且速度 >0.05 m/s）之外，
  新增轨迹派生的 `track_p95/mean`（`t>=2 s` 且实际速度 ≥0.20 m/s）与 `late_p95/mean`
  （`t>=4 s` 且实际速度 ≥0.20 m/s），避免把接近终点低速段的参考切线跳变混入跟踪
  误差；`axis_metrics.csv` 同时保留原始汇总和派生列。

## 2. 单变量一：`lidar_axis_controller.kd`

### 2.1 假设与对照

原控制律为：

```
rate = kp * err + ff * omega_ref - kd * joint_rate
```

在底盘 3 rad/s 自转、云台保持世界光轴时，相对关节角速度 `joint_rate ≈ -3 rad/s`，
因此阻尼项会加入约 `+3*kd` 的偏置；按 `kp=5` 估算稳态误差约 `0.6*kd rad`
（`kd=0.35` 约 12°）。本轮只改 `kd`，在右转外角 `chain_outer` 和直行贴墙
`low_chain` 对照 `0.35 / 0.15 / 0.10 / 0.05 / 0.0`；另外临时测试
`damping_source=axis`（改用光轴绝对角速度作阻尼源，非本轮默认路径）。

结果文件：`docs/2026-12-15/axis_kd_scan/axis_metrics.csv`（包含所有批次与逐轨迹
派生统计）。所有运行均 `action=4`、`pass=True`、停稳、`localization_pass=True`；
速度峰值约 0.2868–0.2877 m/s，`wz` 峰值约 3.003–3.014 rad/s，最小净距 0.150 m，
odom 最大间隔约 20.7–21.8 ms、最大年龄约 10.5–11.8 ms，地图边界告警 0。

### 2.2 `chain_outer`（右转 + 外角，单目标）结果

| kd | 运行数 | 终点误差 mm | track P95° | track 均值° | late P95° | late 均值° | 原 steady P95° |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.35（原默认） | 3 | 28.2–33.5 | 20.1 / 20.6 / 24.0 | −13.6 / −13.7 / −15.4 | 21.0 / 21.8 / 25.2 | −15.1 / −16.3 / −16.8 | 21.3 / 26.1 / 26.4 |
| 0.15 | 2 | 26.1 / 28.5 | 15.0 / 17.0 | −6.3 / −7.4 | 15.0 / 16.5 | −8.1 / −9.4 | 15.6 / 16.5 |
| 0.10 | 1 | 29.0 | 12.9 | −6.6 | 13.4 | −8.2 | 15.1 |
| 0.05 | 1 | 30.3 | 12.3 | −4.6 | 15.3 | −6.2 | 12.2 |
| 0.00 | 2 | 28.1 / 30.2 | 8.6 / 13.7 | −0.4 / −1.6 | 7.9 / 10.8 | −1.9 / −2.7 | 11.2 / 14.5 |

- 在外角右转上，降低 `kd` 与理论方向一致：track 平均偏差从约 −14°/−15° 降到
  `kd=0.15` 的约 −6°/−7°，`kd=0` 接近 0°；track/late P95 同步下降。空地图中
  自由区虚假占据 `kd=0.35` 均为 0，`kd=0.15` 有一次 1 格，其余为 0；全局 255
  格在正常波动范围内（约 8.5k–9.5k）。

### 2.3 `low_chain`（直行贴墙与连续 3 航点）结果

| 工况 | kd | 结果 | 航点误差 mm | track P95° / 均值° | late P95° / 均值° | low80 / low15 格 |
|---|---:|---|---:|---:|---:|---:|
| 单目标 low | 0.35 | action4, pass | 26.6 | 22.6 / −8.1 | 17.9 / −8.4 | 1 / 0 |
| 单目标 low | 0.15 | action4, pass | 26.6 | 30.5 / −3.1 | 7.8 / −4.6 | 3 / 0 |
| 单目标 low | 0.10 | action4, pass | 28.4 | 25.7 / 0.2 | 8.4 / −1.7 | 6 / 0 |
| 单目标 low | 0.05 | action4, pass | 27.8 | 66.1 / 17.8 | 61.8 / 1.4 | 3 / 0 |
| 单目标 low | 0.00 | action4, pass | 27.3 | 33.9 / 1.9 | 10.5 / 2.2 | 5 / 0 |
| 连续 3 航点 low | 0.35 | 3/3, pass | 30.8/31.3/28.8 | 22.8 / −0.7 | 16.7 / 1.1 | 2 / 0 |
| 连续 3 航点 low | 0.15 | 3/3, pass | 27.4/28.4/30.9 | 27.0 / 9.7 | 26.5 / 9.1 | 0 / 0 |
| 连续 3 航点 low | 0.00 | 3/3, pass | 30.5/28.9/29.7 | 38.4 / 9.5 | 30.0 / 12.5 | 5 / 0 |

- 直行单目标上，降低 `kd` 的效应并不单调：`kd=0.05` 的 track P95 达到 66°，
  `kd=0.15` 与 `kd=0` 的 late P95 较低但 track 前期仍有振荡；连续 3 航点时
  `kd=0.35` 的 track/late P95 反而优于 `kd=0.15` 与 `kd=0`（且 `kd=0.15`
  航后出现约 +9° 的持续偏差）。所有组的到点误差均在约 26–31 mm，未出现速度、
  角速度、停稳或定位新鲜度违规。
- 这说明 `kd` 不仅影响自转偏置，还与路径切线更新/停走切换下的阻尼相位耦合；
  仅凭右转外角的改善不能判定低曲率/连续航点场景也安全。

### 2.4 负向候选：`damping_source=axis`

把阻尼源从相对关节角速度改为光轴绝对角速度（保持 `kd=0.35`）的两组结果：

- `chain_outer`：action4/pass，track P95 35.5°/均值 −7.2°，late P95 13.3°/−4.6°；
  `low_chain`：action4/pass，track P95 9.5°/均值 −1.4°，late P95 8.3°/−0.3°。
- 低曲率单目标看似改善，但外角右转的 track P95 比原 joint 源更差（35.5° vs
  20–24°），整体不稳定；不把 `axis` 设为默认，仅保留可选参数并默认 `joint`。

### 2.5 决策

**不修改生产默认值 `kd=0.35`，也不把 `damping_source=axis` 设为默认。** 结果说明
原 `kd` 确有自转相关偏置，但简单降低 `kd` 或更换阻尼源在直行/连续航点或外角上
存在互相矛盾的退化；需要更明确的控制器结构（如自转前馈与阻尼分离）并经过实车
台架/围挡场地验证后再落地。本轮仅保留仿真对照入口和指标，避免在简化动力学里
盲调生产增益。

## 3. 单变量二：扫描投影角分辨率

只改 `pointcloud_to_laserscan.angle_increment`：

- `scanres_720`：`0.00872665 rad`（生产默认，约 720 束）；
- `scanres_1440`：`0.004363325 rad`（约 1440 束）。

场景 `low_chain`、其余参数不变。结果表见 `scan_resolution_metrics.csv`：

| 运行 | action/pass | 终点 mm | 绕行比 | 最小净距 m | 速度/wz 峰值 | 自由区假占据格 | 80mm 格 | 15mm 格 | 全局255格 | 未知比/走廊 | 边界告警 |
|---|---|---:|---:|---:|---|---:|---:|---:|---:|---|---:|
| scanres_720 | 4 / True | 27.7 | 1.016 | 0.150 | 0.2875 m/s / 3.005 | 0 | 4 | 0 | 9149 | 0.343 / 0.161 | 0 |
| scanres_1440 | 4 / True | 27.0 | 1.016 | 0.150 | 0.2876 m/s / 3.007 | 0 | 1 | 0 | 8797 | 0.334 / 0.159 | 0 |

- 预热 `/obstacle_scan` 端点均值从 80 mm/15 mm 的 `2.12 / 3.23` 略增到
  `2.24 / 3.39`（每帧最大均为 6），但最终地图的 80 mm 格反而 4→1、15 mm 仍为 0；
  `slam_toolbox` 0.05 m 栅格/raytrace 清除与 SLAM 更新时序主导了结果，更细角度
  分辨率没有带来低矮物栅格收益，且增加了束数与计算量。
- **决定不修改生产 `angle_increment`**（仍为 `0.00872665`）。低矮物（尤其 15 mm）
  漏检仍是残留项，见 §5。

## 4. 本轮改动清单

- `pb2025_nav_bringup/config/simulation/wall_lab/full_chain_lab.py`
  - 新增 `--axis-kd`（默认 0.35，透传 `lidar_axis_controller.kd`）、
    `--axis-damping-source`（`joint`/`axis`）、`--scan-angle-increment`；
  - 新增 `gimbal_axis_error95_track_deg`、`gimbal_axis_error_mean_track_deg` 汇总字段，
    以及已有 `axis_kd`/`scale` 等元数据记录。
- `pb2025_nav_bringup/config/simulation/wall_lab/full_chain_matrix.py`
  - 新增 `axis` 组（`kd` 扫描、直行/连续航点对照、`damping_source` 对照）与
    `scan_res` 组（720/1440 束）。
- `tools/lidar_axis_controller.py`
  - 增加可选 `damping_source` 参数（默认 `joint`，不改变原默认控制律）；
  - 记录光轴绝对角速度 `axis_rate` 供该对照使用；idle 分支使用同一个 `kd` 参数
    （默认仍为 0.35，保持原默认值）；**默认 `kd` 未改**。
- `docs/2026-12-15/axis_kd_scan/`
  - 本报告、`axis_metrics.csv`（含所有批次与逐轨迹派生统计）、
    `scan_resolution_metrics.csv`。
- 未改动：`chassis_drive.py` 默认行为、`fake_vel_transform`、自滤脚本、Nav2/SLAM
  配置、`start_nav.sh`、下位机固件。

## 5. 残留项与下一步

1. **云台轴线控制**：`kd` 偏置假设被右转外角数据支持，但降 `kd` 在低曲率连续
   航点出现反向退化；下一步应把“自转角速度前馈/阻尼源”与误差阻尼分离，并先在
   实车静止/断使能台架核对云台真实角速度与 IMU 时间基准，再考虑改默认。
2. **15 mm 矮物栅格检出**：720→1440 束无收益；15 mm 地图格仍为 0，80 mm 为
   1–6 格，属于 2D 投影/raytrace 与稀疏命中的边界。若验收要求稳定检出 <2 cm
   障碍，应另立多帧占据/置信度策略并做单变量验证，不能用 `min_height=+0.02`
   （此前已验证会丢 254/254 个 15 mm 点）。
3. **断流恢复**：上一轮已记录 scan/odom 同断时 Nav2 规划器判起终点为障碍及启动
   断流 BT 偶发拒绝；本轮未改变该行为，仍只具备执行端 `freshness_timeout` 保护。
4. **实车安全红线**：若进入实车，仍须在专用“拐角形”四周围挡场地（区外无人员、
   急停与遥控器值守）进行；上电使能、烧录或下发运动指令前先报备车辆状态、动作
   参数与急停/归零条件，遇定位、方向、碰撞或通信异常立即归零停止。

## 6. 复现

```bash
# 在独立工作树、独立输出目录与独立 ROS domain / IGN_PARTITION 执行。
source /opt/ros/humble/setup.bash
source /tmp/fullchain-ros/install/local_setup.bash
export WALL_BUILD=/tmp/spin3-build IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/tmp/spin3-build
cd pb2025_nav_bringup/config/simulation/wall_lab
python3 full_chain_matrix.py /tmp/fc-axis --groups axis
python3 full_chain_matrix.py /tmp/fc-scanres --groups scan_res
WALL_BUILD=/tmp/spin3-build python3 -m pytest -q test_wall.py test_spin_nav.py test_slam_map.py
cd /home/whiper/ros_ws/.worktrees/fullchain
python3 -m pytest -q tools/navigation_diagnostics
```

后续云台相对速度上限扫描与自瞄响应代理评估见
[`../gimbal_limit/README.md`](../gimbal_limit/README.md)。
