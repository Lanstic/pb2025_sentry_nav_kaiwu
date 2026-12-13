# "绕来绕去"与"方向偏移"排查记录 · 2026-12-13 夜

## 一、已修复并验证（上位机侧）

| # | 问题 | 修复 | 验证 |
|---|---|---|---|
| 1 | 规划器反复报 `Either of the start or goal pose are an obstacle!` | `inflation_radius 0.85 → 0.65`、`cost_scaling 4.0 → 3.0` | 修复后一次 2 m 导航到达误差 **11 cm** |
| 2 | CPU 过载（load 15+）导致 TF 年龄 847~1089 ms | 关闭 `terrain_analysis`/`terrain_analysis_ext`（新增 `use_terrain` 参数，默认 False） | TF 中位 **33 ms** / P95 49 ms |
| 3 | 关 terrain 后 `/map` 消失（扫描链路断） | `cloud_in: terrain_map_ext → registered_scan`；`min_height -0.5 → 0.05`；强度过滤 `0.1~2.0 → 0.0~255` | `/map` 198×86，空闲 1487 / 障碍 116 |

## 二、测试脚本自身的两个 bug（已确认）

1. **目标点没查代价地图**：用"当前位置 + 固定距离"直接当目标，经常落进围挡。实测目标格 `cost = 99`、5×5 邻域全 99~100 → **规划器拒绝是正确的**。
2. **空 `PoseStamped` 当取消**：会变成目标 (0,0)，把车开走 2 m。

→ 新脚本 `tools/navigation_diagnostics/accept_test.py`：用 action + odom 距离判到点，取消走 `cancel_goal_async`；目标从代价地图挑自由点。

## 三、仍未闭环：底盘进不了 JETSON 模式

### 现象

遥控器**关闭**状态下，直接给 `/cmd_vel_raw` 发速度：

```
wz = +0.3 rad/s 1 s   → 底盘实测 +29.8°（方向对，幅值 1.73 倍）
vx = +0.2 m/s 1 s     → 位移方向相对底盘 +145~159°（不是 0°）
```

且 vx 测试时底盘角同时变化 → **边转边走** → 位移方向不稳定。

### 根因链（固件 `chassis_behaviour.c`）

```c
if (toe_is_lost(DBUS_TOE) &&
    robot_comm_is_control_active() &&
    !gimbal_cmd_to_chassis_stop_allow_jetson())
{
    chassis_behaviour_mode = CHASSIS_JETSON;             // 只有这条分支用 USB 速度
    chassis_move_mode->chassis_mode = CHASSIS_VECTOR_NO_FOLLOW_YAW;
    return;
}
```

而：

```c
bool_t gimbal_cmd_to_chassis_stop_allow_jetson(void) {
    if (gimbal_behaviour == GIMBAL_CALI || gimbal_behaviour == GIMBAL_MOTIONLESS) return 1;  // ← 挡住
    if (gimbal_behaviour == GIMBAL_ZERO_FORCE && !toe_is_error(DBUS_TOE)) return 1;
    return 0;
}
```

遥控器关闭 → `toe_is_error(DBUS_TOE)` 为真 → 第三条不成立；因此只能是 **`gimbal_behaviour == GIMBAL_MOTIONLESS`**（或 CALI）→ 返回 1 → JETSON 分支不进入 → 底盘继续走 RC 行为（`CHASSIS_VECTOR_FOLLOW_GIMBAL_YAW`，按云台相对角旋转 vx/vy，同时底盘追着云台转）。

**这解释了：方向偏移、边转边走、以及"只有遥控器开着才正常/关着反而乱"的怪现象。**

### 下一步修复（固件，待确认后实施）

两条路，建议 A：

- **A**：`gimbal_cmd_to_chassis_stop_allow_jetson()` 里，当 `toe_is_error(DBUS_TOE) && robot_comm_is_control_active()` 时直接返回 0（USB 控制优先）；
- **B**：调整 `gimbal_behaviour` 在遥控器失联时的默认值，不要落到 `GIMBAL_MOTIONLESS`。

改完需要重新烧录，并用 `+X/+Y` 方向测试确认偏移≈0° 后再做闭环。

## 四、测试前必读

1. **遥控器必须关闭**（固件要求 `DBUS` 失联才用 USB 速度）—— 这是当前的安全设计；
2. 目标点必须**从代价地图挑自由点**（`cost < 50`）；
3. 取消目标只能用 action 的 `cancel_goal_async`；
4. 判到点用 **odom 距离 ≤ 0.15 m 且静止 1 s**，不要只看 nav 的 status。

## 五、当前参数

```
MPPI vx/vy_max 0.30, batch 300, time_steps 25
velocity_smoother 0.30, max_accel/decel 0.8
inflation_radius 0.65, cost_scaling 3.0
relay mode=spin spin_rate=0.15 max_linear 0.40
terrain 关闭；pointcloud_to_laserscan 输入 registered_scan
```
