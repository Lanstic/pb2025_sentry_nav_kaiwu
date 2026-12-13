# 2026-12-13 最终总结：直行贴线与 C 模式闭环通过

## 一、本轮最终修复（全部已推送）

| # | 问题 | 修复 | 实测效果 |
|---|---|---|---|
| 1 | **雷达扫到车体自身**（代价地图在车周围形成障碍环，planner 报 "start or goal pose is an obstacle"） | `pointcloud_to_laserscan`: `min_height 0.05 → 0.50`、`max_height 6.0 → 2.5`（只取墙面高度带，避开雷达高度 0.42 m 以下的车体） | 直行 **绕行比 0.99**、终点误差 **113 mm** |
| 2 | **C 模式双重自转补偿**（轨迹画圈） | 继电器 `world_hold` 默认 `True → False`（`fake_vel_transform` 已按关节角补偿，继电器再补一次会反向旋转） | C 模式 **绕行比 1.10**（原 6.97）、终点误差 **104 mm** |
| 3 | 底盘进不了 JETSON 模式（遥控器关闭时速度方向被旋转 +145~159°） | `gimbal_cmd_to_chassis_stop_allow_jetson()`：遥控器失联 + USB 控制活跃时返回 0 | **+X → +4.6°**、**+Y → +90.0°**（原 +145~159°） |
| 4 | CPU 过载（TF 847~1089 ms） | 关闭 `terrain_analysis`/`terrain_analysis_ext`（`use_terrain` 参数，默认 False） | TF **中位 33 ms** |
| 5 | 关 terrain 后 `/map` 消失 | `cloud_in: terrain_map_ext → registered_scan`、高度/强度过滤调整 | `/map` 恢复（198×86，空闲 1487） |
| 6 | 规划器拒绝（早期） | `inflation_radius 0.85 → 0.65`、`cost_scaling 4.0 → 3.0` | 2 m 导航到达误差 11 cm |

## 二、关键实测数据（遥控器**关闭**时）

### 方向验证（固件方案 A 烧录后）

```
+X 指令 0.2 m/s → 位移方向相对底盘 +4.6°    （正确 ≈0°）
+Y 指令 0.2 m/s → 位移方向相对底盘 +90.0°  （完全正确）
```

### 纯平移直行（relay mode=none）

```
status=4 (SUCCEEDED)  4.2 s  终点误差 113 mm
轨迹 1.38 m / 直线 1.39 m  → 绕行比 0.99
```

### C 模式直行（自转 0.15 rad/s + 云台指终点）

```
status=4 (SUCCEEDED)  4.7 s  终点误差 104 mm
轨迹 1.53 m / 直线 1.40 m  → 绕行比 1.10
```

## 三、测试协议（必须遵守）

1. **遥控器必须关闭** —— 固件设计为"遥控优先"：`chassis_behaviour.c` 要求 `toe_is_lost(DBUS_TOE)` 才进 JETSON 模式。遥控器一开，USB 速度立即失效，方向/绕行数据全部无效。
2. 目标点必须**从代价地图挑整段自由的方向**（`straight_track.py` 已实现）。
3. 取消目标只用 `cancel_goal_async`，绝不发空 `PoseStamped`（会变成目标 (0,0)）。
4. 判到点用 **odom 距离 ≤ 0.15 m + 静止 1 s**。

## 四、当前参数

```
MPPI vx_max/vy_max 0.30, batch_size 300, time_steps 25
velocity_smoother 0.30, max_accel/decel 0.8
inflation_radius 0.65, cost_scaling 3.0
relay: world_hold=false, mode=spin 0.15, max_linear_speed 0.40
pointcloud_to_laserscan: cloud_in=registered_scan, min_height 0.50, max_height 2.5, 强度 0~255
terrain_analysis / terrain_analysis_ext: 关闭（use_terrain 默认 False）
```

## 五、提交记录

| 仓库 | 提交 | 状态 |
|---|---|---|
| 上位机 `waypoint_test` | `b5ed68a` 自观察+双重补偿修复 | ✓ 已推送 |
| 上位机 | `4062ee8` 总结文档 | ✓ 已推送 |
| 上位机 | `3477cdf` 绕行根因 | ✓ 已推送 |
| 固件 `fix/chassis-motion-telemetry` | `207b325` JETSON 放行（已烧录） | ✓ 已推送 |
| 固件 | `769f368` 单次旋转（已烧录） | ✓ 已推送 |

## 六、待办（下次上电）

1. **保持遥控器关闭**，重跑一次 `dir_probe.py x pos`（期望 ≈0°）+ `straight_track.py 1.5`（两种模式各一次）确认可复现；
2. 近墙/拐角场景测试；
3. 小陀螺（自转 0.3）高速版本测试（当前 0.15，稳妥起见先低速）。
