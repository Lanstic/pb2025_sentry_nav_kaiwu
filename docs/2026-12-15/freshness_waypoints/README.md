# 2026-12-15 接力轮：125 ms 新鲜度门限与连续航点全链路验证

本轮接续 `89beacc` 的生产全链路仿真，不改实车、不开串口、不使能、不烧录，也不向实车
话题发布速度。所有运行均在独立工作树、独立 ROS domain 与独立 Gazebo partition 中执行。
原工作区 15 个暂存文件的索引与差异保持原样，`git diff --cached --binary | sha256sum`
仍为
`a2712d21ea94662a9178d0bf5fb6a018a30533e3713e3b5078e79184b412a92a`。

## 1. 接手状态核对

- 上位机 `pb2025_sentry_nav_kaiwu`：本地与远端 `waypoint_test` 均指向
  `89beaccc81c11f03d28a9ba7b4ada94ef5f4f55c`（`test(仿真): 升级 Gazebo wall_lab
  生产全链路与故障边界`）。
- 下位机 `sentry_ctrl`：本地与远端 `fix/chassis-motion-telemetry` 均指向
  `ad96f5a29ca6da9ede65f5fc1e7b193473de5ec6`；本轮未修改固件。
- 已归档文档：`docs/2026-12-15/full_chain_lab/README.md` 与配套 7 份指标/基线文件；
  `docs/2026-12-15/spin3_slam/README.md` 已含 `low_mask` 上界修正说明；
  `docs/2026-12-15/deployment.md` 记录 Jetson 入口和回退边界。

已闭环/保留结论：

1. 生产过滤 `pointcloud_self_filter(full)` + `pointcloud_to_laserscan(min_height=-0.35)`
   在本仿真中到点且无自由区虚假占据；`raw`/`cylinder`/`ground` 均因假占据或未知中止。
2. `min_height=+0.02` 会丢失全部 15 mm 矮物点（254/254→0），因此保留生产 `-0.35`。
3. 3 rad/s 场景必须显式设置 `chassis_drive` 的 `max_total_wz>=3`；云台相对角速度上限
   8 rad/s 可保持外角右转轴线，3 rad/s 与 0.8 rad/s 均会饱和并造成显著轴线误差。
4. 已落地 `chassis_drive` 的云台系→车体系 `R(+q)` 补偿（对应固件
   `CHASSIS_USB_FRAME_ROTATE=0`）；`fake_vel_transform`、自滤脚本、SLAM 配置和固件未改。
5. 干净基线的真实全链路可重复到点（终点误差约 26–45 mm，停稳，净距 0.150 m，
   线速度峰值约 0.288 m/s，实际自转约 3.006 rad/s，odom 最大间隔约 21 ms）。

仍有残余偏差或待实车确认的项目：

- 125 ms 新鲜度此前仅是验收/监视口径，链内执行节点没有按 125 ms 拒收；本轮对其做
  可开关实现与仿真单变量验证，但**默认关闭**，见 §2。
- 2.5 s 处 odom/TF/scan 同时断流 300 ms 时，即使执行端按门限零输出，Nav2 仍可能因
  断流后的局部/全局代价地图状态出现规划失败；该问题不等于执行器门限能解决。
- 启动 300 ms odom/TF 陈旧下的 Nav2 规划/BT 恢复存在偶发时序失败（本轮复跑可见）。
- 15 mm 矮物地图格仍处于检出边缘（0–1 格），80 mm 矮物为 2–7 格；点级保留正常，
  但 0.05 m 栅格与稀疏投影下的栅格检出率需要独立评估。
- 实车云台真实相对速率、轮速偏航/尺度、时钟与 DDS 抖动仍需在专用围挡场地上确认。

## 2. 单变量一：`chassis_drive.freshness_timeout`（默认关闭）

### 2.1 实现

修改 `tools/chassis_drive.py`：

- 新增参数 `freshness_timeout`（秒，默认 `0.0` 关闭）、`odom_topic`（默认
  `/odometry`）；新增对 `/odometry` 的订阅。
- `fresh_samples()` 同时检查两条数据流的**接收年龄**（`time.monotonic()`）与**消息头
  年龄**（ROS 时间），任一缺失或超过门限即判定不新鲜；允许 10 ms 以内的未来时间戳
  容差，与现有 `nav_health` 口径一致。
- `tick()` 在输入超时检查之后检查 odom 与关节遥测；不新鲜时发布零
  `linear.x/linear.y/angular.z`，立即清除 `spin_latch`、`wz_spin` 与 `cmd_t`，
  避免断流期间继续平移或滑行自转。
- 单位测试 `tools/navigation_diagnostics/test_arrival.py` 新增 4 项：门限边界/缺失/
  未来时间戳、odom 或 joint 任一陈旧时零输出并清自转锁存、数据新鲜时正常输出。
- `tools/navigation_diagnostics` 全套 84 项通过；`wall_lab` 25 项通过。

**默认保持 0（关闭）**：既有实车历史样本 `line02` 中 `/odometry` 回调年龄 P95 约
110 ms、最大约 144.7 ms，若直接把 125 ms 门限设为默认会在实车造成偶发停车抖动；
需在实车核对源时间戳、时钟同步与抖动分布后，通过启动参数
`-p freshness_timeout:=0.125` 显式开启。本轮只在仿真中验证候选门限。

### 2.2 仿真单变量结果

设置：`low_chain`，`full`，`min_height=-0.35`，spin 3 rad/s，
`max_total_wz=3`，`gimbal_max_rate=8`，其余与上一轮相同；只改变
`freshness_timeout` 为 0 或 125 ms。`freshness_metrics.csv` 含 `fc-fresh2` 的
6 组完整对照，`fc-fresh3/4` 为启动陈旧组的追加重复批次（合计 10 行，带 `batch` 列）。

| 批次/运行 | gate ms | action | 终点误差 mm | 停稳 | 最小净距 m | odom 最大间隔/年龄 ms | 拒收帧 | stale 样本数/零指令数 | stale 指令速度/实际速度 max | loc | pass |
|---|---:|---:|---:|---|---:|---|---:|---:|---|---|---|
| fresh2/base_gate0 | 0 | 4 | 45.2 | True | 0.150 | 21.5 / 10.7 | 0 | 0 / 0 | n/a | True | True |
| fresh2/base_gate125 | 125 | 4 | 30.0 | True | 0.150 | 21.0 / 10.6 | 0 | 0 / 0 | n/a | True | True |
| fresh2/startup300_gate0 | 0 | 4 | 27.7 | True | 0.150 | 300.0 / 280.0 | 3 | 3 / 3 | 0.000 / 0.000 | False | False |
| fresh3/startup300_gate0 | 0 | 4 | 28.3 | True | 0.136 | 319.7 / 299.9 | 4 | 4 / 0 | 0.210 / 0.275 | False | False |
| fresh4/startup300_gate0 | 0 | 4 | 28.2 | True | 0.150 | 299.9 / 280.1 | 3 | 3 / 3 | 0.000 / 0.000 | False | False |
| fresh2/startup300_gate125 | 125 | **6** | 1776.2 | True | 0.028 | 300.0 / 239.9 | 3 | 3 / 3 | 0.000 / 0.000 | False | False |
| fresh3/startup300_gate125 | 125 | **6** | 2533.7 | True | 0.150 | 320.1 / 300.1 | 4 | 4 / 3 | 0.203 / 0.211 | False | False |
| fresh4/startup300_gate125 | 125 | 4 | 26.9 | True | 0.150 | 320.0 / 300.0 | 4 | 4 / 3 | 0.204 / 0.194 | False | False |
| fresh2/stall300_gate0 | 0 | 4 | 28.9 | True | 0.150 | 319.9 / 300.0 | 4 | 4 / 0 | 0.210 / 0.287 | False | False |
| fresh2/stall300_gate125 | 125 | 4 | 26.9 | True | 0.150 | 319.9 / 300.0 | 4 | 4 / 3 | 0.210 / 0.286 | False | False |

补充：`fresh1` 预跑中 base gate0/125 均到点；startup gate0 到点，startup gate125
首次也到点（终点 27.2 mm）；stall gate125 到点（终点 26.4 mm）。归档 CSV 以带完整
stale 指标的 `fresh2/3/4` 为准。

关键观察：

- **干净基线无回归**：gate 0 与 125 ms 均 `action=4`、停稳、`loc=True`、`pass=True`；
  终点误差 30–45 mm、净距 0.150 m、速度峰值 0.288 m/s、wz 峰值 3.006–3.008 rad/s，
  odom 最大间隔约 21 ms、年龄约 11 ms。
- **2.5 s 处 300 ms 断流**：gate0 在全部 4 个 `odom_age>125 ms` 样本上仍有
  `cmd=0.210 m/s`、实际速度约 0.287 m/s、wz 约 2.87 rad/s，故障窗口位移 76.5 mm；
  gate125 在 4 个超龄样本中 3 个已为全零指令，实际速度由约 0.286 衰减到 0.018 m/s，
  故障窗口位移 46.2 mm。首个超龄样本年龄约 129.8 ms 仍保留上一周期指令，原因是
  `chassis_drive` 定时器周期为 20 ms；下一采样点（约 190 ms）已归零，符合
  “125 ms 门限 + ≤20 ms 控制周期”的预期响应。stall 组两端 `loc=False`（按定义
  最大年龄超限），`action=4` 不改变故障判定。
- **启动 300 ms 断流**：gate0 在 `fresh3` 中于 odom/TF 陈旧期间仍收到
  `cmd=0.21 m/s` 并实际移动（stale 样本速度峰值 0.275 m/s），gate125 在门限触发后
  将其归零；但 gate125 在 3 个归档批次中有 2 次出现 `action=6`（BT 在约 1.2 s 触发
  `Either of the start or goal pose are an obstacle`，backup 恢复报
  `Collision Ahead`）。同一规划/BT 错误在 `fresh3` 的 gate0 中也被记录（随后取消并
  重发目标恢复），因此不能据此断言门限触发导致失败；样本量小且 Nav2/SLAM 调度时序
  敏感，需要多 seed/多批次与实车验证。无论结果如何，**门限未解决断流后的导航规划
  恢复问题**，只提供执行端失效关闭保护。

### 2.3 判断

`freshness_timeout=0.125` 作为执行端失效关闭保护在仿真中表现符合预期：干净基线
不受影响，执行端在超龄后清自转锁存并零输出，降低断流期间的继续行驶位移。由于真实
`/odometry` 年龄抖动（历史最大 144.7 ms）、启动断流下 Nav2 自身恢复失败与缺少实车
时钟/时序验证，本轮将参数以**默认关闭**方式落地，不改变现有启动脚本和实车停车行为。

## 3. 单变量二：连续航点全链路

`full_chain_lab.py` 增加可选 `--waypoint-distances`（沿已知道路按弧长依次发送多个
`NavigateToPose` 目标）；默认仍为单目标。新增汇总字段 `waypoints_total`、
`waypoints_succeeded`、`waypoint_statuses`、`waypoint_errors_m`、`waypoint_leg_s`；
`pass` 同时要求全部航点成功。场景/参数不变：full 过滤、spin 3、`max_total_wz=3`、
云台 8、gate 125 ms；`waypoint_metrics.csv`。

| 运行 | 场景 | 航点数 | 成功 | 各航点误差 mm | 各段耗时 s | 终点误差 mm | 停稳 | 绕行比 | 最小净距 m | 速度 max | wz max | 光轴稳态 P95° | loc | 假占据格 | 边界告警 |
|---|---|---:|---:|---|---|---:|---|---:|---:|---:|---:|---:|---|---:|---:|
| wp_single_low | low_chain | 1 | 1/1 | 30.4 | 11.88 | 28.2 | True | 1.039 | 0.150 | 0.2877 | 3.010 | 24.9 | True | 0 | 0 |
| wp_multi_low | low_chain | 3 | 3/3 | 29.4 / 28.7 / 28.0 | 4.52 / 4.57 / 4.92 | 26.1 | True | 1.053 | 0.150 | 0.2868 | 3.007 | 27.7 | True | 0 | 0 |
| wp_multi_outer | chain_outer | 3 | 3/3 | 31.0 / 28.7 / 31.2 | 4.08 / 4.22 / 5.02 | 28.8 | True | 1.159 | 0.150 | 0.2871 | 3.006 | 32.4 | True | 0 | 0 |

- 三次运行全部 `action=4`、`pass=True`，各航点均在 35 mm GoalChecker 容差内并由真值
  复核 ≤31.2 mm；最后 1 s 指令全零、实际速度 <0.02 m/s，按 50 ms 轨迹采样停稳位移
  0.0 mm（采样分辨率内）。
- 连续 3 航点在直线贴墙场景与右转外角场景均 3/3 到点；`chain_outer` 的 3 段弧长
  耗时 4.08/4.22/5.02 s，绕行比 1.159（曲线路径本身），最小净距 0.150 m，无自由区
  虚假占据，无地图边界告警；`low_chain` 与 `wp_multi_low` 的 80 mm 矮物格分别为
  4 与 3 格，15 mm 格本轮仍为 0。
- 与上一轮单目标结果相比，连续目标没有引入到点误差、速度/角速度超限或定位新鲜度
  回归（odom 最大间隔 20.7–21.6 ms、最大年龄 10.5–11.8 ms，均远低于 125 ms）。
- 注：`wp_single_low` 日志中也出现过一次规划器短暂拒绝（后续恢复并到点），说明当前
  仿真中 Nav2 规划/BT 时序存在偶发抖动，后续多航点验收应增加重复次数或固定调度。

## 4. 低矮物检出诊断（10–15 mm 边界）

本轮在 `full_chain_lab.py` 增加预热期扫描端点与点云点数记录，运行一次基线
（`low_obstacle_diagnostic.json`）：

- 预热 121 帧中，点云平均 875.7 点/帧、最大 960 点/帧；`/obstacle_scan` 端点落在
  80 mm 盒内均值 2.13/帧、最大 6；落在 15 mm 盒内均值 3.27/帧、最大 6。
- 最终 `/map`：80 mm 矮物格 2、15 mm 矮物格 1；自由区虚假占据格 0；全局代价 255
  格 9115（未知比 0.344，走廊 0.162）；到点误差 28.7 mm，`pass=True`。
- 历史同配置运行中 80 mm 为 2–7 格、15 mm 为 0–1 格，说明 15 mm 障碍并非完全不可见
  而是处于 0.05 m 栅格/稀疏投影的检出边缘；点级保留（254/254）不能等价于稳定栅格
  命中。生产 `min_height` 保持 `-0.35`，不通过抬高窗线换取虚假占据下降。

## 5. 本轮改动清单

- `tools/chassis_drive.py`：新增 `freshness_timeout`（默认 0 关闭）、`odom_topic`、
  `/odometry` 订阅、`fresh_samples()` 及 tick 失效关闭逻辑（清自转锁存/缓存）。
- `tools/navigation_diagnostics/test_arrival.py`：4 项新鲜度/继电器回归测试。
- `pb2025_nav_bringup/config/simulation/wall_lab/full_chain_lab.py`：
  - 支持 `--freshness-timeout-ms` 透传 `chassis_drive`；
  - 汇总 `stale_odom_*`、`fault_window_*`、预热低矮物端点、点云点数；
  - 支持 `--waypoint-distances` 连续航点与逐航点状态/误差/耗时。
- `pb2025_nav_bringup/config/simulation/wall_lab/full_chain_matrix.py`：新增
  `freshness`、`waypoints` 单变量组。
- `docs/2026-12-15/freshness_waypoints/`：本报告、`freshness_metrics.csv`、
  `waypoint_metrics.csv`、`low_obstacle_diagnostic.json`。

未改动：`fake_vel_transform`、`pointcloud_self_filter.py`、`slam_toolbox`/Nav2 配置、
`tools/start_nav.sh`、下位机仓库。`tools/chassis_drive.py` 新参数默认关闭，因此现有
启动入口行为不变。

## 6. 未解事项与下一步建议

1. **125 ms 门限的实车验证**：先在断使能、静止状态下用 `/odometry` 与
   `/serial/gimbal_joint_state` 录制至少 60 s 的头/接收年龄分布，确认无 >125 ms
   持续抖动后，再通过专用场地、急停与遥控器值守逐步验证
   `freshness_timeout:=0.125`；本轮未改 `start_nav.sh` 默认值。
2. **断流后的导航恢复**：`stall300` 显示即使执行端零输出，scan 同时陈旧会让
   Nav2 规划器把起点/目标判为占据；需要单独设计（例如扫描/代价地图新鲜度监控、
   BT 恢复策略或人工介入），不能在未验证前盲目放宽代价地图或恢复参数。
3. **启动断流的规划抖动**：`startup300` 中 BT/costmap 的一次性 `start or goal pose
   are an obstacle` 需要多 seed 复现与日志时序对齐；当前归档显示门限不改变干净基线，
   但对启动故障成功率不能下结论。
4. **低矮物栅格检出**：15 mm 矮物地图命中 0–1 格。若验收要求稳定检出 <2 cm 障碍，
   应单独对照扫描密度/投影分辨率或带置信度的多帧占据策略，不能采用已证明丢失
   254/254 点的 `min_height=+0.02`。
5. **实车约束**：云台相对速率 ≥ 自转 + 转向增量、轮地偏航与尺度偏差、真实 DDS 时序
   仍为实车验证项。实车测试必须在专用“拐角形”四周围挡场地进行，测试区外无人员，
   现场有急停与遥控器值守；上电使能/烧录/下发运动指令前先报备车辆状态、动作参数
   与急停/归零条件，遇定位、方向、碰撞或通信异常立即归零停止。

## 7. 复现

```bash
# 在独立工作树执行；使用独立 out 根目录、ROS domain 和 IGN_PARTITION。
source /opt/ros/humble/setup.bash
source /tmp/fullchain-ros/install/local_setup.bash
export WALL_BUILD=/tmp/spin3-build IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/tmp/spin3-build
cd pb2025_nav_bringup/config/simulation/wall_lab
python3 full_chain_matrix.py /tmp/fc-fresh --groups freshness
python3 full_chain_matrix.py /tmp/fc-wp --groups waypoints
WALL_BUILD=/tmp/spin3-build python3 -m pytest -q test_wall.py test_spin_nav.py test_slam_map.py
cd /home/whiper/ros_ws/.worktrees/fullchain
python3 -m pytest -q tools/navigation_diagnostics
```

下一轮云台轴线阻尼 `kd` 与扫描角分辨率对照见
[`../axis_kd_scan/README.md`](../axis_kd_scan/README.md)。
