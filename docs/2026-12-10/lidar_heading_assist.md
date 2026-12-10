# 雷达朝向跟随路径（lidar_heading_assist）方案

> 日期：2026-12-10 夜（跨到 12-11 凌晨）
> 状态：**已接线、默认关闭、零速透传已验证；未启用**

## 1. 背景与问题

资金限制导致雷达只能装在**云台左侧**：

- 安装位置：车体 **+y 方向**（云台左侧）
- 安装朝向：`yaw +90°`、`pitch +60°`
- 后果：车体挡住 **-y 侧**视野，右侧（-y）基本扫不到

目标：**让底盘 +y 轴实时平行于规划路径切线**，等价于让雷达"一直往前看"。

## 2. 方案设计

### 2.1 节点

`~/lidar_heading_assist.py`（Python / rclpy，无需编译）

### 2.2 数据链路

```
nav 速度指令
   └─► fake_vel_transform（现有）──► /cmd_vel_raw      ← 本次把输出话题改到这里
                                        │
                              lidar_heading_assist     ← 新节点，叠加转向
                                        │
                                     /cmd_vel  ──► standard_robot_pp_ros2 → 下位机
```

- `enabled=false`（默认）：**纯透传**，行为与改动前完全一致
- 只有显式 `ros2 param set /lidar_heading_assist enabled true` 才生效

### 2.3 控制律

```
雷达正视轴 = 底盘 +y = ψ + 90°
路径切线   = θ（取机器人最近点向前 lookahead 处的方向）
目标航向   ψ* = θ − 90°
转向输出   wz = clamp(kp · wrap(ψ* − ψ), ±max_wz)
```

### 2.4 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `path_topic` | `/plan` | 全局路径 |
| `input_cmd_topic` | `/cmd_vel_raw` | 来自 fake_vel_transform |
| `output_cmd_topic` | `/cmd_vel` | 发给驱动 |
| `lidar_axis_yaw` | `+π/2` | 雷达正视方向相对底盘 +x 的角度（+90° = +y） |
| `kp` | 1.5 | 航向 P 增益 |
| `max_wz` | 0.8 rad/s | 转向限幅（与 behavior_server 的 0.6 同量级） |
| `lookahead` | 0.5 m | 沿路径取切线的前视距离 |
| `min_speed` | 0.05 m/s | 低于此速度不转向（避免原地打转） |
| `path_timeout` | 3.0 s | 路径过期则停止辅助 |

## 3. 关键前提（**阻塞项，必须先解决**）

当前导航架构是 **导航系 = 底盘系**（`chassis_frame: base_footprint`）：

- nav 下发的 `(vx, vy)` 是**底盘坐标系**的
- 一旦底盘被辅助节点转起来，同样的 `(vx, vy)` 在世界里就指向别处
- **结果：路径会弯** ❌

要让辅助真正可用，导航系必须是**世界稳定**的（不跟随底盘旋转）：

| 方案 | 做法 | 前提 |
|---|---|---|
| **A（推荐）** | 导航系改为**雷达/云台系**（TF 恒等），速度指令按「云台-底盘关节角」旋转到底盘系 | **云台必须世界稳像**（车体转、云台不转） |
| B | 导航系绕 z 固定旋转 90°（把"前方"定义为 +y） | 只适用于直线，路径一弯就失效 |

## 4. 执行计划

1. **验证云台是否世界稳像**（零风险→低风险）
   - 用 `/cmd_vel_raw` 直接下发 `wz`，让底盘原地低速旋转约 2 s
   - 同时记录：`gimbal_yaw_joint`（IMU yaw）、`gimbal_yaw_odom_joint`、底盘 yaw（odom）
   - 判据：底盘 yaw 变化而 IMU yaw **基本不变** → 稳像成立
2. **据结果选方案**
   - 稳像 → 方案 A：改 `fake_vel_transform` 的 TF/速度旋转策略（导航系 = 雷达系）
   - 不稳像 → 只能停在方案 B，或考虑加装机械稳像
3. **低速验证**：方案 A 就绪后，0.2 m/s 直道 + 转弯，观察横向偏差是否维持
4. **逐步提速**：0.4 → 0.8 → 1.0 m/s，每档记录横向偏差、转向是否抖动

## 5. 当前状态

| 项 | 状态 |
|---|---|
| `~/lidar_heading_assist.py` | 已写，语法通过 |
| `mppi_chassis.yaml`：`output_cmd_vel_topic: /cmd_vel_raw` | 已改（src + install） |
| `start_nav.sh` 启动辅助节点 | 已加（`enabled=false`） |
| 零速透传验证 | ✅ `/cmd_vel_raw` 20 条 → `/cmd_vel` 30 条，内容一致 |
| 云台是否稳像 | ❓ 未验证（下一步） |
| 启用 | ❌ 未启用 |

## 6. 风险与回退

- 辅助节点始终在链路里：若它崩溃，`/cmd_vel` 断流 → 驱动 300 ms 后自动零速（安全）
- 回退：`ros2 param set /lidar_heading_assist enabled false`，或把 `output_cmd_vel_topic` 改回 `/cmd_vel` 并移除启动行
- 底盘原地旋转需要约 1 m 半径净空（车体 800 mm）
