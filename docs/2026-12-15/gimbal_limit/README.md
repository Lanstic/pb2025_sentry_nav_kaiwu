# 2026-12-15 云台相对速度上限单变量仿真与自瞄响应评估

本轮只做本机 Gazebo/ROS 2 与纯 Python 执行器代理仿真，未连接实车 Jetson、
未打开串口、未使能/烧录、未向实车话题下发任何云台或底盘指令。实车测试必须另按
安全流程报备。原工作区 15 个暂存文件及索引保持原样，`git diff --cached --binary |
sha256sum` 仍为
`a2712d21ea94662a9178d0bf5fb6a018a30533e3713e3b5078e79184b412a92a`。

## 1. 全链路相对速度上限扫描

设置：`chain_outer`（右转外角），`full`，`min_height=-0.35`，spin 3 rad/s，
`max_total_wz=3`，`gimbal_gain=8`，`kd=0.35`，`freshness_timeout=0.125`；
为隔离云台相对上限，`lidar_axis_controller.max_rate` 统一设为 20 rad/s（默认 8）。
只改 `gimbal_max_rate`：`3 / 4 / 4.5 / 5 / 6 / 8 rad/s`。
结果见 `gimbal_limit_metrics.csv`。

| 相对上限 rad/s | action/pass | 终点 mm | 绕行比 | 最小净距 m | 速度/wz 峰值 | 光轴 P95/稳态° | track P95/均值° | 关节实测 min..max rad/s | 光轴角速度 min..max rad/s |
|---:|---|---:|---:|---:|---|---:|---:|---:|---:|
| 3.0 | 4 / True | 29.0 | 1.020 | 0.150 | 0.2877 / 3.010 | **114.1 / 119.8** | 28.6 / −17.8 | −3.00 .. 1.22 | −1.23 .. 1.21 |
| 4.0 | 4 / True | 28.1 | 1.018 | 0.150 | 0.2877 / 3.003 | 37.8 / 22.9 | 20.4 / −13.4 | −4.00 .. 1.20 | −1.23 .. 1.21 |
| 4.5 | 4 / True | 29.2 | 1.022 | 0.150 | 0.2876 / 3.007 | 33.4 / 22.8 | 20.0 / −15.0 | −4.20 .. 1.20 | −1.21 .. 1.21 |
| 5.0 | 4 / True | 26.4 | 1.092 | 0.150 | 0.2877 / 3.019 | 46.5 / 42.0 | 24.5 / −14.6 | −4.21 .. 1.20 | −1.23 .. 1.21 |
| 6.0 | 4 / True | 28.6 | 1.020 | 0.150 | 0.2877 / 3.009 | 34.3 / 26.7 | 21.9 / −13.7 | −4.21 .. 1.20 | −1.21 .. 1.21 |
| 8.0 | 4 / True | 28.6 | 1.037 | 0.150 | 0.2877 / 3.003 | 23.3 / 22.3 | 23.3 / −12.1 | −3.88 .. 0.00 | −0.88 .. 1.21 |

- 全部组 `action=4`、`pass=True`、停稳、`localization_pass=True`，终点 26–29 mm，
  最小净距 0.150 m，线速度峰值约 0.288 m/s，wz 峰值 3.00–3.02 rad/s；自由区
  虚假占据 0，地图边界告警 0；全局 255 格 8.5k–9.3k、未知比 0.328–0.346。
- **3 rad/s 是硬瓶颈**：关节相对速率被限幅在 −3.0 rad/s，光轴稳态误差 119.8°；
  因全向底盘无需朝向即可到点，位置仍到点，但激光光轴指向已失效。
- **4.0 rad/s 仍略受限**：关节速率触及 −4.0 rad/s 上限，但稳态误差已降到 22.9°；
  **4.5 rad/s 起关节需求 −4.2 rad/s 不再被截断**，光轴 P95/track 进入平台。
  5.0 的稳态 42° 与 6/8 的差异来自路径切线/调度波动；整体看 4.5–8 rad/s 的
  lidar 跟踪性能同量级，继续提高不改善导航跟踪。
- 该仿真执行器内部修正权限为 ±1.2 rad/s，因此导航所需相对速率约为
  `自转 3 + 修正 1.2 = 4.2 rad/s`；8 rad/s 与实际峰值 4.2 rad/s 之间已有约
  1.9 倍余量，**单纯取消上限不会降低现有 20–26° 的残余轴线误差**（残余主要来自
  `kd*joint_rate` 偏置与切线更新，不是速度上限）。

## 2. 自瞄目标阶跃代理测试

针对发射机构自瞄的反应速度，新增 `wall_lab/gimbal_aim_step.py`，使用与
`full_chain_lab` 相同的简化执行器律：

```
rel_rate = clip(-spin + clip(gain*err, ±1.2), ±cap)
base_yaw += spin*dt
joint += rel_rate*dt
lidar_abs = base_yaw + joint
```

测 60° / −60° 目标阶跃（±2° 以内保持 0.2 s 记为到位），底盘自转 0 或 3 rad/s；
结果见 `aim_step_proxy_metrics.csv`。底盘自转 3 rad/s 时：

| 相对上限 rad/s | +60° 到位时间 s | −60° 到位时间 s | −60° 最大相对/绝对角速度 rad/s | 是否可达 |
|---:|---:|---:|---:|---|
| 3.0 | 1.135 | **不可达（残余 −60°）** | 3.0 / 0.0 | 否 |
| 4.0 | 1.135 | 1.285 | 4.0 / 1.0 | 是 |
| 4.5 | 1.135 | 1.135 | 4.2 / 1.2 | 是 |
| 5.0 | 1.135 | 1.135 | 4.2 / 1.2 | 是 |
| 6.0 | 1.135 | 1.135 | 4.2 / 1.2 | 是 |
| 8.0 | 1.135 | 1.135 | 4.2 / 1.2 | 是 |

- 自转 0 rad/s 时，各上限（≥3）结果相同：±60° 到位 1.135 s。
- **自转 3 rad/s、上限 3 rad/s 时，反向阶跃完全不可达**：相对速度被钳在 −3 rad/s
  恰好抵消自转，光轴绝对角速度 0；这直接说明若云台相对速度上限等于自转速率，
  自瞄在逆自转方向没有修正能力。
- 上限 4 rad/s 时反向绝对速度只有 1.0 rad/s，到位 1.285 s；4.5 rad/s 起达到
  该代理模型的 ±1.2 rad/s 修正平台，±60° 均 1.135 s。
- 本代理的 ±1.2 rad/s 是现有仿真执行器的绝对修正上限，不是固件 GYRO/PID 或
  电机实测带宽；它不能评估把绝对修正能力提高到 1.2 rad/s 以上的收益。该限制需
  在实车云台台架上用独立角度指令与 IMU/编码器反馈标定。

## 3. 面向实车的速率上限建议

先区分两个容易混淆的限值：

1. **固件 `USB_GIMBAL_MAX_RATE = 3.0 rad/s`**（`application/gimbal_task.h`）：
   作用于 USB 云台**绝对设定值** `usb_gimbal_yaw_set` 的变化率，不是相对关节
   速度硬限幅；它限制自瞄/上位机绝对目标阶跃的设定值爬升速度。
2. **云台相对关节速度上限**（本轮仿真 `gimbal_max_rate` 及其执行器代理）：
   底盘自转时，绝对角速度与相对关节速度满足
   `相对速度 = 绝对角速度 − 底盘自转角速度`。要逆着 3 rad/s 自转以绝对速率
   `R_aim` 修正，云台至少需要 `3 + R_aim` 的相对速度能力（转向同向时为
   `R_aim − 3`，通常不是瓶颈）。

按此关系：

- 仅满足 3 rad/s 小陀螺下的导航光轴跟踪（代理修正上限 1.2 rad/s）：
  `3 + 1.2 = 4.2 rad/s`，工程上取 **4.5–5 rad/s** 即可到平台；
- 若保留当前固件绝对目标上限 `USB_GIMBAL_MAX_RATE=3.0 rad/s`，并希望**自瞄在
  自转反向仍能按完整 3 rad/s 绝对速率**修正：最小需要 `3 + 3 = 6.0 rad/s`；
- 考虑自转超调（仿真观测 3.01–3.02 rad/s）、控制/采样与电机电流裕量，
  建议实车相对速度上限先按 **7 rad/s** 验证（最低不低于 **6 rad/s**，上限不必
  超过 8 rad/s）。8 rad/s 在仿真中不改善导航跟踪，只多留约 1 rad/s 机械余量；
  无限制没有收益且会增加过冲、电流/发热与机械冲击风险。
- 若把固件 `USB_GIMBAL_MAX_RATE` 从 3 调高到 `R`，相对速度能力必须同步满足
  `≥ 3 + R`（例如 R=4→7、R=5→8 rad/s）。当前固件没有单独的电机相对速度宏，
  实车能达到多少相对速度取决于电机/电流环/供电与云台负载，必须先在静止/断使能
  台架上测量绝对角阶跃响应和反向自转修正，再决定是否烧录或改宏。
- 实车验证前必须先确认专用“拐角形”围挡场地、区外无人员、急停与遥控器值守，
  报备动作参数与急停/归零条件；上电使能/烧录/下发运动指令前不得只凭本仿真结果
  直接放开。本轮未连接实车 Jetson、未进行任何实车操作。

## 4. 改动与复现

改动：
- `full_chain_lab.py`：新增 `--axis-max-rate`，输出 `gimbal_joint_rate_min/max`、
  `gimbal_axis_rate_min/max` 与 `axis_max_rate` 元数据；
- `full_chain_matrix.py`：新增 `gimbal_limit` 组（3/4/4.5/5/6/8 rad/s）；
- 新增 `gimbal_aim_step.py` 与 `test_gimbal_aim_step.py`（3 项测试）；
- 本报告与 `gimbal_limit_metrics.csv`、`aim_step_proxy_metrics.csv`。

复现：

```bash
# 隔离工作树，独立输出目录/ROS domain/IGN_PARTITION
source /opt/ros/humble/setup.bash
source /tmp/fullchain-ros/install/local_setup.bash
export WALL_BUILD=/tmp/spin3-build IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/tmp/spin3-build
cd pb2025_nav_bringup/config/simulation/wall_lab
python3 full_chain_matrix.py /tmp/fc-glim --groups gimbal_limit
python3 gimbal_aim_step.py /tmp/fc-aim/aim_metrics.csv
python3 -m pytest -q test_gimbal_aim_step.py test_wall.py test_spin_nav.py test_slam_map.py
cd /home/whiper/ros_ws/.worktrees/fullchain
python3 -m pytest -q tools/navigation_diagnostics
```
