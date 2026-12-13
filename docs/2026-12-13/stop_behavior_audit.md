# 到点停车与"漂移"复核 · 2026-12-13 晚

## 结论先行

**"到点后继续漂移"不是定位漂移，而是两件事叠加**：

1. **导航提前报 SUCCEEDED**（实测提前约 0.8 m），之后底盘仍在执行残余指令继续前进约 2 s；
2. 观察者把这段**真实运动**误读成"odom 漂移"。

真正停稳后（指令与轮速均归零）**12 s 内位置漂移 < 15 mm**，底盘 yaw 变化 −0.22°，**不存在持续漂移**。

## 证据

### A. 固件停车（直接 /cmd_vel，不经过导航）

```
归零 -> |v| < 0.02 m/s 用时        22 ms
停车后 4 s 轮速积分位移            0.0 mm
停车后 4 s 底盘 yaw 变化          -0.06°
```

固件侧停车干净，问题不在下位机。

### B. 到点窗口同步记录（关节角 + odom + 三级指令，20 Hz）

```
t=0.0   status=-1  odom(-1.79,+1.56)   起点
t=1.1   status=2   EXECUTING
t=3.1   status=4   SUCCEEDED  odom(-1.82,+1.82)   ← 距目标仍有 750 mm
t=3.1~4.1  cmd 仍 0.27/0.19                        ← 报成功后继续走
t=5.1   cmd 归零   odom(-1.76,+2.46)              ← 实际停在离目标 10 mm
t=5.1~17.5  odom 位移 <10 mm，chassis 变化 -0.22°  ← 停稳后不漂
```

### C. 用 NavigateToPose action 复核（只认本次 goal 的 UUID）

```
action SUCCEEDED @3.3s，距目标 826 mm
t=4.1 距离 55 mm，cmd 与轮速全 0
t=4.1~10.3 距离 55~58 mm，odom 漂移 <15 mm
```

### D. 排除项

| 怀疑 | 实测 | 结论 |
|---|---|---|
| LIO 静止漂移 | 真静止 12 s 位移 **8.4 mm** | 排除 |
| 假里程计 `/odometry_fake` 偏差 | 与 `/odometry` 差 **17 mm** | 排除 |
| `map→odom` 偏移 | identity，`map→base` 与 odom 差 12 mm | 排除 |
| 到点容差过大 | `xy_goal_tolerance = 0.15` | 排除 |
| 规划路径截断 | 路径终点距目标 **30 mm** | 排除 |
| 云台被带动 | 静止 12 s 相对角变化 **0.00°** | 排除 |

## 仍未定位的一点

导航为何在距目标约 0.8 m 时返回 SUCCEEDED —— 上述排除项都没有解释。下一步建议：

1. 在 controller_server 打开 debug 日志，抓 `GoalReached` 判定时的 `query_pose` 与 `goal_pose`；
2. 或直接把 `general_goal_checker.xy_goal_tolerance` 临时改到 0.05 m，看"提前成功"的距离是否跟着变（变 → 就是 goal checker 的输入位姿问题；不变 → 在 BT/controller 返回码）。

## 验收判定（已实现，替代"看导航状态"）

`tools/navigation_diagnostics/accept_test.py`：

- 用 **NavigateToPose action**，只认本次 goal（`goal_handle` 的 result future），不再读 `status_list[-1]`（会读到上一条 goal 的残留状态）；
- **到点判据 = `/odometry` 到目标距离 ≤ 0.15 m 且 1 s 内 |v| < 0.02**；
- 到点后观察 12 s，输出距离、指令、轮速、odom 漂移；
- 取消用 `goal_handle.cancel_goal_async()`，**绝不发布空 PoseStamped**（那会变成目标 (0,0)，实测把车开走 2 m）。

## 本轮参数（已提交 9c4cdee）

| 项 | 值 |
|---|---|
| MPPI `vx_max`/`vy_max` | 0.30 / 0.30 |
| `max_accel`/`max_decel` | 0.8 |
| `batch_size`/`time_steps` | 300 / 25 |
| relay `spin_rate` | 0.15 rad/s |
| relay `max_linear_speed` | 0.40 |

降 batch 后：`/odometry` 31.6 → 41.4 Hz，TF 年龄中位 847 → 84 ms。
