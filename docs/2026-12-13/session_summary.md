# 2026-12-13 导航排查总结与交接

## 一、本轮完成（按验证状态分类）

### A. 已实车验证 ✓

| 项 | 改动 | 证据 |
|---|---|---|
| 规划器拒绝规划 | `inflation_radius 0.85 → 0.65`、`cost_scaling 4.0 → 3.0` | 修复后一次 2 m 导航到达误差 **11 cm**；`/map` 起点与目标均 free |
| CPU 过载 | 关闭 `terrain_analysis`/`terrain_analysis_ext`（`use_terrain` 参数，默认 False） | terrain 节点 0；`component_container` 78%→70%；TF 年龄 847~1089 ms → **中位 33 ms / P95 49 ms** |
| 关 terrain 后 `/map` 消失 | `cloud_in: terrain_map_ext → registered_scan`；`min_height -0.5 → 0.05`；强度过滤 `0.1~2.0 → 0.0~255` | `/map` 198×86，空闲 1487 / 障碍 116 |
| 固件停车 | （无改动，验证） | 归零→\|v\|<0.02 **22 ms**；停车后 4 s 位移 **0.0 mm** |
| 固件单次旋转 | `CHASSIS_USB_FRAME_ROTATE 0`（12-13 早） | Code 78272→78128；已烧录 Verified OK |

### B. 已构建、**未烧录**（实车离线）

| 项 | 改动 | 构建 |
|---|---|---|
| 底盘进不了 JETSON 模式 | `gimbal_cmd_to_chassis_stop_allow_jetson()` 在「遥控器失联 + USB 控制活跃」时返回 0 | ARMCC 0 warning；armlink 0 error；Code 78128→**78096**；hex 240773，SHA256 `87DC7FFB…` |

### C. 定位到但未修复（测试脚本侧）

- 目标点未查代价地图（实测目标格 `cost=99`、5×5 邻域全 99~100 → 规划器拒绝是**正确**的）
- 空 `PoseStamped` 当取消 → 变成目标 (0,0)，实测把车开走 2 m
- → 已在 `tools/navigation_diagnostics/accept_test.py` 修正（action + odom 判据 + 自由目标筛选）

## 二、根因链（"绕来绕去"）

```
① 目标点落进围挡（cost=99）            → planner 拒绝（正确）
② 关 terrain 后扫描链路断（无 /map）    → planner 无静态层 → 拒绝
③ 遥控器开着 → 固件走 RC 分支            → USB 速度不生效
④ 遥控器关着但 gimbal_behaviour=MOTIONLESS
   → gimbal_cmd_to_chassis_stop_allow_jetson() 返回 1
   → JETSON 模式进不去 → 底盘走 FOLLOW_GIMBAL_YAW
   → vx/vy 按云台相对角旋转 + 底盘追云台     → "方向偏 + 边转边走 + 绕圈"
```

①②已修 ✓、③是设计 ✓（测试时要关遥控器）、④已改代码待烧 ✗。

## 三、方向测量的关键数据（遥控器关闭、旧固件）

```
wz = +0.3 rad/s 1 s   → 底盘 +29.8°（方向对，幅值 1.73 倍）
vx = +0.2 m/s 1 s     → 位移方向相对底盘 +145~159°（应 0°）
                       且底盘角同时变化 → 边转边走
```

## 四、上电后的执行顺序

```bash
# 1) 烧录新固件（上位机 Windows，DAP-Link）
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
  -c "program E:/RM/sentry_ctrl/MDK-ARM/standard_tpye_c/standard_tpye_c.hex verify reset exit"

# 2) 起栈（terrain 已默认关闭）
bash ~/start_nav.sh

# 3) 方向验证（遥控器必须关闭）
python3 ~/dir_probe.py x pos     # 期望「相对底盘」≈ 0°
python3 ~/dir_probe.py y pos     # 期望 ≈ +90°

# 4) 直行闭环（自由目标 + odom 判据）
python3 ~/accept_test.py 1.5 12

# 5) 若方向仍偏，回到固件查 CHASSIS_VECTOR_FOLLOW_GIMBAL_YAW 是否仍被选中
```

## 五、参数现状

```
MPPI vx_max/vy_max 0.30, batch_size 300, time_steps 25
velocity_smoother 0.30, max_accel/decel 0.8
inflation_radius 0.65, cost_scaling 3.0
relay mode（默认 spin 0.15）, max_linear_speed 0.40, world_hold true
terrain 关闭; pointcloud_to_laserscan 输入 registered_scan, min_height 0.05, 强度 0~255
```

## 六、提交状态

| 仓库 | 提交 | 推送 |
|---|---|---|
| 上位机 `waypoint_test` | `3477cdf`（根因文档） | ✓ 已推送 |
| 固件 `fix/chassis-motion-telemetry` | `207b325`（JETSON 放行） | ✗ **未推送**（GitHub 不可达） |

> 网络恢复后：`git -C E:\RM\sentry_ctrl push origin fix/chassis-motion-telemetry`
