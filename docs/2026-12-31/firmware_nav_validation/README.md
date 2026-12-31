# 下位机 1ceb3a0 固件导航验证 · 2026-12-31

## 测试固件

- 仓库：`SIT-OneToThree/sentry_ctrl`，`main` = **`1ceb3a0`**
  (`tune(gimbal,shoot): zero-pullback trigger brake and balanced yaw friction FF (v41 verified)`)
- 相对上次导航验证版本 `115f883` 的 9 个提交只涉及：
  `gimbal_task.c/.h`、`robot_comm.c`、`shoot.c/.h`；`chassis_task.c` 未变化
- `YAW_SPEED_PID_MAX_IOUT=12000` 仍保留；0x5A 控制帧 49B 长度/字段/CRC 不变
- 新增 0x0D 50Hz 射击/电调遥测，0x03 状态位扩展；0x5A 的
  `chassis.yaw/pitch/roll/leg_lenth` 复用为云台速度/加速度前馈（当前上位机仍填 0）

## 1. b105 原地验证（18:00 左右）

启动：`bash ~/start_nav.sh map /home/paimiomio/maps/b105`（默认 `floor=0.75/lat4`），
无自瞄节点、无导航目标、无 `/cmd_shoot`。

- 导航生命周期激活成功，健康检查 `ok=true`，odom/scan 约 20 Hz，TF 约 48 ms，joint 约 15 ms
- 6 秒串口统计：
  - `/serial/imu` 50.5 Hz
  - `/serial/gimbal_joint_state` 50.7 Hz
  - `/serial/robot_motion` 51.0 Hz
  - 新 0x0D 包未造成上位机解析报错；驱动日志仅启动瞬间 2 次 `usb is not ok` 和 1 次
    `CRC16 error`，之后无新增
- 小陀螺：`/cmd_mode_request=2`；`robot_motion.wz` 均值 **2.998 rad/s**（2.85–3.17）
- `/cmd_vel` 302 帧全部为 0，无平移
- 云台世界角保持：`/odometry` yaw 6 秒变化 **0.0116 rad（约 0.66°）**，平均速率 -0.002 rad/s
- 未下发导航目标、未做 prior map 定位（`small_gicp` 等待初始位姿）；测完已 `start_nav.sh stop`

## 2. 旧地图完整决策路线实车验证（18:22–18:23）

地图：`/home/paimiomio/maps/slam_20261219-151100`
航点：`sim_test.csv`（0/1 home_site，2 gain_region，3 defend_region）
导航参数：`SENTRY_NAV_POLICY_FLOOR=0.90 SENTRY_NAV_LAT_ACCEL=4.0`，双雷达，最高档 1.8 m/s
启动：导航栈（`run.fhFGsuHC`）+ `~/ros_ws/decision_ws/run_decision.sh` + `/referee_state`
持续发布 `hp=400, zone_status=true, is_defence=false`；**未启动自瞄节点**，不发布 `/cmd_shoot`。

决策状态：`PATROL`（仅启动瞬间等待裁判消息时 `WAIT_REFEREE` 一次）

| 目标 | 到达时刻 | 结果 |
|---|---:|---|
| 航点 0 (-0.84, 1.62) home_site | 18:22:37 | 到达 |
| 航点 1 (-0.62, 0.81) home_site | 18:22:41 | 到达 |
| 航点 2 (-0.97, -4.96) gain_region | 18:22:51 | 到达 |
| 航点 3 (4.25, -1.12) defend_region | 18:23:05 | 到达 |
| 返回航点 0 (-0.84, 1.62) | 18:23:13 | 到达 |

小陀螺联动：

- 到达 `gain_region` 后决策请求 `mode=4`；日志显示实际约 **8.08 rad/s**
- 切往 defend 前先请求 `mode=2`，减速到 **3.04 rad/s**（≤3.40 阈值）后才发送目标
- `spin.log`：`mode 2 -> 4 @18:22:51`，`mode 4 -> 2 @18:22:57`

导航日志统计（`run.fhFGsuHC/navigation.log`）：

- `Optimizer fail = 0`
- `Running backup = 0`
- `Aborting handle = 0`
- `Extrapolation Error = 0`
- `Control loop missed = 0`
- `Reached the goal` 6 次（包含启动阶段重复到点判定）

测试完成后已停止决策节点、裁判发布和导航栈，当前无托管进程。

## 3. 结论

- 新固件没有改变底盘/小陀螺接口，导航原地和完整决策路线均正常；
- 云台世界保持、3↔8 rad/s 切换、串口 50Hz 遥测都稳定，未出现解析/CRC/优化器失败；
- 0x0D 新遥测与 0x03 状态位扩展未影响当前上位机导航链路；
- 说明：新固件下尚未重新跑 b105 原顺序平滑路线（40.67m 那条），本次完整路线验证在
  `slam_20261219-151100` 决策巡逻路线上完成。
