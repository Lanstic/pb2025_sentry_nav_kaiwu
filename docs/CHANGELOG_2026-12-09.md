# 2026-12-09 工作日志（MPPI / 自转 / 定位）

> 结论先行：**今天没有把「4 rad/s 自转 + 高速直线导航」跑通**。定位、变换、固件限制三方面都有问题，
> 其中最关键的两条在文末「关键发现」。代码里最后一批改动**未经验证**，下次接手请从第 6 节继续。

## 1. 今天的目标

- 控制器换成 MPPI（`goal_approach_controller` 包 `nav2_mppi_controller`）
- 巡航速度提到 **2.5 m/s**
- 自转 **4 rad/s**
- 「全程保持自转」

## 2. 已提交的改动（commit `7af025e`）

| 文件 | 内容 |
|---|---|
| `sensor_scan_generation` | TF 查询失败不再返回单位阵（旧逻辑把位姿直接设成原点，高转速时造成 0.4~0.5 m 跳变）；速度差分改用消息时间戳并设 dt 下限，消除 100+ rad/s 的角速度尖峰 |
| `fake_vel_transform` | 补偿角改为 IMU(200 Hz) 积分 + odom 慢速修正；新增 `always_spin` + 20 Hz 空闲保活；新增 `sensor_msgs` 依赖 |
| `mppi_trial.yaml` | `vx_max ±2.5`、`vx_std/vy_std 0.15→0.8`、`batch_size 600→1000`、`init_spin_speed 4.0`、`always_spin true` |

> 该提交**只在本地**，推送时 GitHub 网络不通（见第 7 节）。

## 3. 今天的实测数据（供回归对照）

| 场景 | 结果 |
|---|---|
| 自转速度（IMU 实测 vs 指令） | 指令 4.0 → 实测 **3.90 rad/s**；指令 2.0 → 1.94 ✅ 固件没问题 |
| `/odometry` 漂移（静止自转 6 s, 4 rad/s） | dx=0.46 m / dy=0.38 m |
| 同上，2 rad/s | 0.18 / 0.17 m |
| 同上，**停止自转** | **0.034 / 0.064 m** ✅ 空闲自转是漂移主因 |
| `/odometry` |wz| 中位 / 均值（4 rad/s） | 3.83 / **20.7**（大量尖峰） |
| 3 m 目标（IMU 补偿角，云台≈0°） | 横向偏差 2.20 m → **0.27 m**，终点 0.30 m |
| 3 m 目标（spin=0） | 未到达，终点误差 4.95 m ❌ |
| 5 m 目标（云台角≈164°） | 未到达，横向偏差 1.67 m，撞墙 ❌ |

## 4. 关键发现

### 4.1 云台角不是固定的（今天最重要的发现）

```
gimbal_yaw_joint:  164.0°  →（10 分钟后）→  65.8°
```

我们的 TF 是**静态恒等**（`base_footprint → gimbal_yaw` 无旋转），等于假设云台与底盘始终同向。
实际云台会被固件驱动到任意角度，于是：

- 导航按「雷达/云台系」规划，底盘按「底盘系」执行 → **方向整体旋转了云台角**
- 当云台 ≈164° 时，「前进」到底盘几乎变成「后退」→ 车直直撞墙
- 轨迹里 `cmd` 与底盘反馈反号（约 180°），与此完全吻合

### 4.2 固件有两个硬限制

```c
// application/chassis_task.h
#define NORMAL_MAX_CHASSIS_SPEED_X 1.0f   // 底盘 vx 上限 1.0 m/s（不是 2.5）
#define NORMAL_MAX_CHASSIS_SPEED_Y 1.0f   // 底盘 vy 上限 1.0 m/s

// application/chassis_power_control.c
#define POWER_LIMIT 80.0f                 // 功率/电流限制：自转耗电大时会整体缩放轮速
```

实测：指令 0.3 m/s，底盘反馈只有约 0.05 m/s（**约 17%**），自转时平移被严重"饿死"。
→ **想跑到 2.5 m/s，必须先改固件限幅**（1.0 → 2.5 或更高），并评估功率限制。

### 4.3 命令链路本身没有符号错误

```
nav2 /cmd_vel → 驱动 cmdVelCallback（原样）→ 发包 speed_vector.vx/vy/wz
            → 固件 robot_comm.c:832（原样）→ chassis_jetson_control（原样）
            → chassis_vector_to_mecanum_wheel_speed
```

麦轮解算与逆解自洽（已验算）。RC 驾驶正常，说明底盘/电机/运动学无误。
问题只在「云台-底盘坐标系」这一层。

## 5. 未提交、未验证的改动（重要）

`~/ros_ws_mppi/src/fake_vel_transform`（该工作区**不在 git 里**）已改为：

1. 补偿角改为订阅 `/serial/gimbal_joint_state` 的 `gimbal_yaw_joint`（真值，替代 IMU 积分）
2. TF `gimbal_yaw → gimbal_yaw_fake` = `R(-joint)` → **导航系 = 底盘系**（云台转动对导航不可见）
3. `odometry_fake` 同样做 `-joint` 的 yaw 补偿
4. 速度平移**原样透传**（不再旋转），只保留自转 wz 注入
5. 已编译（21:03），**未做任何测试**

推导依据：设 fake 帧 = gimbal − α，底盘 = gimbal − joint，则底盘速度指令应为
`R(-(α − joint))·v_fake`。选 α = joint（即 TF 用 −joint）时，旋转量为 0 → 平移透传 ✅

## 6. 下次接手的验证顺序（从零风险开始）

1. **standalone 节点单测**（零风险）：单独起 `fake_vel_transform_node`，输出到测试话题，
   校验 `TF/伪里程计/速度`三者一致（导航系=底盘系时，平移应原样透传）
2. **0.5 m @ 0.2 m/s 落地测试**：看横向偏差与 chassis 反馈方向
3. 逐步加长/提速；每次只改一个变量
4. 确认固件 gimbal 的行为（稳像 / 跟随 / 固定），必要时**把云台固定在 0°** 做基线
5. 全链路正常后，再改固件速度上限到 2.5 m/s 并重测

## 7. 其他记录

- GitHub 推送今天多次失败（`Recv failure: Connection was reset`），提交只在本地
- Jetson 今天崩过两次（load 9~11），`/tmp` 会被清空，测量脚本需现场重建
- `ros_ws_mppi` 是非 symlink 安装：改 `mppi_trial.yaml` 后必须同步到 `install/` 或重新 `colcon build`
- 车今天撞墙一次（云台 164° 导致反向行驶），需检查轮组/结构是否受损
