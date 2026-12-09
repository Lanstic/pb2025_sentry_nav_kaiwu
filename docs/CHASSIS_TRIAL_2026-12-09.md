# Chassis 坐标系试验记录（2026-12-09 晚）

> 背景：白天发现「云台相对底盘转了 164° 而 TF 恒等」，导致导航下发的前进到底盘变成后退、撞墙。
> 这份记录整理的是随后在 Jetson 上新建 `ros_ws_chassis_trial` 工作区做的一整套改造与验证结果。

## 0. 一句话结论

已把「导航坐标系 = 底盘系」这条链路打通，并用独立验证脚本跑通闭环：

- `action_status = 4 (SUCCEEDED)`
- 前进 0.23~0.26 m，**最大横向偏差 1.5~2.4 cm**
- 底盘实测峰值 0.193 m/s（指令 0.200 m/s）

代价是**保守基线**：巡航 0.25 m/s、自转强制关闭。

## 1. 新工作区

```
~/ros_ws_chassis_trial/
├── src/
│   ├── fake_vel_transform        （新增 chassis_frame 模式）
│   ├── goal_approach_controller  （接近段平滑过渡）
│   ├── pb2025_nav_bringup        （mppi_profile + 动态 TF）
│   └── sensor_scan_generation    （定位时间戳/角速度修正）
├── chassis_reality_check.py      （独立闭环验证）
├── test_scan_odometry.py         （扫描/里程计检查）
├── validation_20261209_222357/   （带 bag 的验证产物）
└── odom_deployment_20261209_224703/
```

> ⚠️ **该工作区不在 git 里**。下面列出的改动目前在 `~/ros_ws_chassis_trial/src` 中，
> 需要时要从这里同步回 `pb2025_sentry_nav_kaiwu`（`waypoint_test` 分支）。

## 2. `~/start_nav.sh` 重写

| 项 | 变化 |
|---|---|
| 工作区 | `ros_ws_mppi` → **`ros_ws_chassis_trial`** |
| 导航参数 | 新增 `mppi_profile:=chassis`、`use_joy_teleop:=False` |
| 驱动参数 | 新增 `use_robot_description:=False` |
| 静态 TF | **脚本不再发布**；底盘 TF 由 `fake_vel_transform` 动态发，雷达安装 TF 由 launch 发 |
| 进程清理 | 按精确 pattern 匹配、`TERM` 后轮询等待、检查 `/dev/ttyACM0` 占用，**拒绝起第二套** |
| 就绪判定 | 同时等待 `lifecycle_manager_slam` 与 `lifecycle_manager_navigation` 的 `Managed nodes are active`（45 s 超时） |
| 环境 | `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`、`FASTRTPS_DEFAULT_PROFILES_FILE` |

## 3. `mppi_chassis.yaml`（新 MPPI profile）

```yaml
controller_server:
  ros__parameters:
    odom_topic: odometry_fake
    min_y_velocity_threshold: 0.001
    FollowPath:
      plugin: "goal_approach_controller::GoalApproachController"
      inner_plugin: "nav2_mppi_controller::MPPIController"
      approach_distance: 1.0
      approach_velocity: 0.2
      approach_transition_distance: 0.65      # 新增：接近段平滑过渡
      motion_model: Omni
      model_dt: 0.05
      time_steps: 40
      batch_size: 1000
      iteration_count: 1
      vx_max: 0.25
      vx_min: -0.25
      vy_max: 0.20
      wz_max: 0.0
      vx_std: 0.2
      vy_std: 0.2
      wz_std: 0.05
      prune_distance: 2.5
      PathAlignCritic:
        offset_from_furthest: 12

fake_vel_transform:
  ros__parameters:
    init_spin_speed: 0.0
    spin_while_moving: true
    always_spin: false
    chassis_frame: base_footprint
    chassis_joint_topic: serial/gimbal_joint_state
    chassis_yaw_joint: gimbal_yaw_odom_joint

velocity_smoother:
  ros__parameters:
    max_velocity: [0.25, 0.20, 0.0]
    min_velocity: [-0.25, -0.20, 0.0]
```

> 主参数 `nav2_params.yaml` **没有改动**，全部调参集中在 profile 里（便于切换 `mppi_profile:=trial|chassis`）。

## 4. `fake_vel_transform`：新增 `chassis_frame` 模式

### 4.1 动态底盘 TF

订阅 `/serial/gimbal_joint_state`，取 `chassis_yaw_joint`（默认 `gimbal_yaw_odom_joint`），
发布 **`base_footprint → gimbal_yaw`** 的动态 TF（原来是一条恒等静态 TF）。

> `gimbal_yaw_odom_joint` 来自固件 `ReceiveJointState` 的 `data.yaw`（驱动 `publishJointState()` 缓存），
> 语义上属于"固件 odom 参考系下的 yaw"。实测约 0.7°，与 IMU 的 `gimbal_yaw_joint`（约 164°）完全不同，
> **不要混用**。

### 4.2 启动即校验（防止误配置）

`chassis_frame` 非空时强制要求：

- `spin_while_moving=false`
- `always_spin=false`
- `init_spin_speed=0`
- `chassis_frame` 不能等于 `robot_base_frame` / `fake_robot_base_frame`

任一不满足直接抛 `std::invalid_argument`，**不允许"自转 + chassis 模式"混用**。

### 4.3 安全兜底

- 关节数据超过 **300 ms** 未更新 → 立即下发零速并停止发布
- 里程计超过 500 ms、速度指令超过 250 ms → 同样零速

### 4.4 坐标系推导

```
fake = gimbal − chassis_joint_yaw
速度：v_chassis = R(−chassis_joint_yaw) · v_fake
```

非 chassis 模式仍保留原来的 IMU 积分 + odom 慢速修正逻辑（不影响 chassis 模式）。

## 5. `sensor_scan_generation`：定位跳变修正

1. **TF 查询与发布改用 odometry 时间戳**（原先用点云时间戳，二者不同步会造成位姿错位）
2. `twist.linear` 旋转到**子坐标系**（符合 REP-105：twist 在 child frame）
3. 四元数差分加**符号归一化**（`w<0` 时取反）并 `normalize()`，消除 180° 翻转导致的角速度尖峰

## 6. `goal_approach_controller`：接近段平滑

新增 `approach_transition_distance`（默认 0，需 ≤ `approach_distance`）：

```
distance ∈ [approach_distance − transition, approach_distance]
    → 限速从 v_max 线性过渡到 approach_velocity
```

避免原来在 1 m 处速度硬切造成的前后抖动。

## 7. `pb2025_nav_bringup` launch

- 新增 `mppi_profile` 参数（`trial` | `chassis`，默认 `trial`），映射到
  `config/reality/mppi_trial.yaml` / `mppi_chassis.yaml`，合并后写入临时参数文件
- `chassis` profile 额外启动 `lidar_mount_tf`（`robot_base_frame → lidar_frame` 静态 TF）
- 新增 `use_joy_teleop` 参数（默认 True，`start_nav.sh` 传 False）

## 8. 验证结果

### 8.1 独立验证脚本 `chassis_reality_check.py`

流程：`ComputePathToPose` + `FollowPath`（只跑局部走廊，不依赖全局地图）→ 记录位姿/速度/底盘反馈 → 落 bag。

| 指标 | validation_20261209_222357 | odom_deployment_20261209_224703 |
|---|---|---|
| action_status | 4 (SUCCEEDED) | 4 (SUCCEEDED) |
| 前进距离 | 0.261 m | 0.229 m |
| **最大横向偏差** | **1.5 cm** | **2.4 cm** |
| 终点误差 | 9.8 cm | 5.2 cm |
| 峰值底盘速度 | 0.194 m/s | 0.193 m/s |

### 8.2 轮速 / LIO 对齐（`trial_alignment.json`）

```json
{
  "peak_command_mps": 0.2001,
  "peak_estimated_chassis_speed_mps": 0.1934,
  "wheel_forward_integral_m": 0.2210,
  "lio_forward_displacement_m": 0.3072,
  "lio_lateral_displacement_m": -0.0012,
  "wheel_feedback_after_trial_mps": 0.0,
  "aligned_by": "ROS bag receive time; serial RobotMotion has no embedded timestamp"
}
```

结论：

- 速度跟随很好（0.200 → 0.193，误差 3.5%）
- **直线性极好**（横向位移 -1.2 mm）
- **LIO 位移比轮式积分大 ~39%** → 尺度存疑，短距离无感，长距离会累积

## 9. 待办 / 待确认

1. **LIO 尺度**：0.307 m vs 0.221 m（+39%），需要核实 lidar odom 尺度（外参 / point_lio 配置）
2. **`gimbal_yaw_odom_joint` 语义**：建议在驱动注释里写清（底盘 yaw 还是云台 odom yaw）
3. **速度上限**：目前 0.25 m/s；固件 `NORMAL_MAX_CHASSIS_SPEED_X/Y = 1.0`，要到 2.5 m/s 必须先改固件
4. **入库**：`ros_ws_chassis_trial` 全部改动目前不在 git，需整理成 diff 同步到 `waypoint_test`
5. **自转**：chassis 模式当前强制关闭；若要加回「小陀螺」，需要另设机制（不能与 chassis 模式混用）

## 10. 复现命令

```bash
# 启动（chassis profile，保守速度，零自转）
bash ~/start_nav.sh

# 独立闭环验证（会自己发 ComputePathToPose + FollowPath）
cd ~/ros_ws_chassis_trial && python3 chassis_reality_check.py
```
