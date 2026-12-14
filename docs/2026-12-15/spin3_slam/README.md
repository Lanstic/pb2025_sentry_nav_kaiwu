# 2026-12-15 实机射线 Gazebo 闭环：SLAM 建图/定位与 3 rad/s 小陀螺 MPPI

> 2026-12-15 后续修正：原 `slam_spin.py::low_mask()` 仅下界 `z>0.01`，未限制上界，
> 会把矮物投影范围内 z≈3 m 的天花板回波计入 `low_points_total`。后续轮次已把
> 上界修为 `z <= h + 0.02` 并增加测试；修正后的低矮物保留统计与故障边界结果见
> [生产全链路 wall_lab 回归](../full_chain_lab/README.md)。本页原表保留为历史记录。

本轮只在 x86_64 本机使用 Gazebo Fortress、真实静态录包射线、Point-LIO 与真实 Nav2 MPPI 插件做闭环。
未打开串口、未使能、未烧录、未向实车或 ROS 控制话题发布速度；未修改实车启动配置、生产自滤脚本或下位机。
原工作区 15 个暂存文件的二进制差异 SHA-256 仍为
`a2712d21ea94662a9178d0bf5fb6a018a30533e3713e3b5078e79184b412a92a`。
上位机同步至 `waypoint_test` @ `2737662`，下位机工作区分支为
`fix/chassis-motion-telemetry` @ `ad96f5a`。

![对比图](comparison.png)

文件：

- [3 rad/s SLAM 实验指标](slam_spin3.csv) · [逐帧定位轨迹](slam_spin3_trace.csv)
- [0 rad/s 对照](slam_spin0.csv) · [云台 0.8 rad/s 限速敏感性](slam_gimbal08.csv)
- [3 rad/s MPPI 矩阵](spin3_mppi.csv)

## 1. 小陀螺与云台独立控制链路核对

- **上位机速度链**：`MPPI(mppi_profile:=chassis) → /cmd_vel_controller →
  fake_vel_transform（按关节角回到车体系）→ /cmd_vel_raw → chassis_drive 继电器 →
  /cmd_vel → standard_robot_pp_ros2 → /dev/ttyACM0 0x01 帧`。
  `mppi_chassis.yaml` 中 `wz_max=0`，自转只由继电器 `spin` 模式或直接 `/cmd_vel` 提供；
  `world_hold=false`，避免重复逆旋转。
- **3 rad/s 配置注意**：`tools/chassis_drive.py` 默认 `spin_rate=0.4`、`max_total_wz=1.5`。
  若只设 `mode:=spin spin_rate:=3` 而不把 `max_total_wz` 提到 ≥3，总角速度会被 1.5 rad/s 截断。
  `test_arrival.py` 的自转用例已经显式使用 `spin_rate=3, max_total_wz=3`。
  当前 `start_nav.sh` 默认 `mode:=none`，不会自动自转。
- **下位机 `fix/chassis-motion-telemetry` @ `ad96f5a`**：
  - JETSON 模式条件：`toe_is_lost(DBUS_TOE) && control_active &&
    !gimbal_cmd_to_chassis_stop_allow_jetson()`；进入后 `CHASSIS_VECTOR_NO_FOLLOW_YAW`
    直接采用 0x01 的 `vx/vy/wz`（`CHASSIS_USB_FRAME_ROTATE=0`，不再二次旋转）。
  - `robot_comm_get_mode_request()`（`tracking` 字节）仍保留在 `robot_comm.c`，但应用层没有调用点；
    JETSON 模式不会自动叠加固件经典小陀螺（`CHASSIS_AUTO_SPIN` 只由遥控器中位/键盘 Ctrl+Z 触发）。
  - `control_active = 底盘指令新鲜 OR 云台指令新鲜`（200 ms 底盘 / 500 ms 云台超时）。
    光轴控制器持续 20/50 Hz 发云台指令时，车静止也能维持 JETSON 模式并保持云台在线。
  - 云台 USB 独立控制：`usb_gimbal_valid && !remote_override` 时云台任务直接进入
    `GIMBAL_MOTOR_GYRO`，以绝对角设定值限速逼近（`USB_GIMBAL_MAX_RATE=3.0 rad/s`）；
    遥控器有输入后优先保持 8 s。固件 GYRO/PID 在 `main` 最近 7 个提交里继续调过
    （yaw 死区 0.02→0.008 rad、KP 4→5、KD 0.5→0.1），这些提交尚未进入 `fix/...` 分支，
    也未在本次烧录记录中。
  - 0x01 帧 20 Hz 同时携带底盘 `vx/vy/wz` 与云台 `pitch/yaw`（`timestamp=0` 只算心跳）；
    0x08 遥测平移在 `fix` 分支已乘 √2，上位机不得重复放大。

## 2. Gazebo 闭环设置

- 真实数据：`jetson_static_20261209_214830/bag/bag_0.db3` 的 `/livox/lidar` 射线方向，
  每帧约 8,110 个回波；映射消费者按 stride 8 抽样（平均 1,092 点，接近生产“约 749 点级”量级）。
- 场景 `low`：右侧墙 x≈0.55 m（车身最小净距 0.15 m），左侧 x∈[-1.20,-0.90]、
  y∈[1.80,2.10] 放 80 mm 高矮障碍物；底盘 0.20 m/s 沿 +Y 移动，启动后自转 3 rad/s。
- 独立云台：目标为路径切线方向（+Y），关节指令 `rate = -chassis_wz +
  clip(kp*err, ±1.2)`，再限幅到 `gimbal_max_rate=3.0`（与固件 `USB_GIMBAL_MAX_RATE` 同量级）。
- 本体过滤：采用生产 `tools/pointcloud_self_filter.py` 的圆柱参数（圆心 base_footprint/
  yaw 轴中心、半径 0.50 m 即直径 1.0 m、z∈[0,1.0] m）与 `ground_mask()`；
  扫描投影高度窗沿用 `min_height=-0.35, max_height=1.5`，栅格 0.05 m。
- 运行：300 个录包帧、32 帧静止预热后开始运动，共 269 个活动帧，seed 42；
  Point-LIO 与 IMU 由 `lio.py` 喂入，最大消息时间间隔 51.89 ms，无丢失帧。

## 3. SLAM 建图与定位结果

### 3.1 定位与地图边界（完整过滤，TF 延迟 40 ms）

| 运行 | 位置误差 P95 / 最大 | 航向 P95 | 丢失帧 | 里程计最大间隔 | 实际自转均值/最大 | 云台光轴误差 P95 | 地图边界最小/最终余量 | 越界告警 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [spin 0](slam_spin0.csv) | 20.4 / 23.9 mm | 0.178° | 0 | 51.89 ms | 0 / 0 | 0° | 0.063 / 0.212 m | 0 |
| [spin 3 rad/s](slam_spin3.csv) | 25.7 / 31.1 mm | 0.208° | 0 | 51.89 ms | 2.94 / 3.00 rad/s | 0.07° | 0.063 / 0.212 m | 0 |
| [spin 3，云台 0.8 rad/s 限速](slam_gimbal08.csv) | 31.1 / 40.2 mm | 0.405° | 0 | 51.87 ms | 2.94 / 3.00 rad/s | 171.5° | 0.063 / 0.212 m | 0 |

- 云台能以 ≥3 rad/s 独立保持世界朝向时，3 rad/s 自转只把位置 P95 从 20.4 mm 增到 25.7 mm、
  航向 P95 从 0.178° 增到 0.208°，无定位丢失，地图边界无越界告警。
- 若云台相对角速度只能到约 0.8 rad/s（12-11 实车历史测值），3 rad/s 底盘自转无法被云台抵消，
  光轴世界朝向滞后 171.5°；Point-LIO 仍能跟踪雷达自身姿态（位置 P95 31 mm、航向 P95 0.405°），
  但 TF/注册延迟会把地图明显抹开（见 3.3）。这要求实车云台速率能力必须覆盖自转速率。

### 3.2 本体过滤/地面与矮障碍物单变量（spin 3 rad/s，TF 延迟 40 ms）

| 变体（仅改一项） | 保留点数均值 | 圆柱剔除累计 | 地面剔除累计 | 80 mm 矮物点保留 | 自由区虚假占据格 | 墙面格 | 矮物占据格 |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw（不过滤） | 1092 | 0 | 0 | 1634/1634 | 3247 | 484 | 62 |
| cylinder（仅本体圆柱） | 1082 | 2805 | 0 | 1634/1634 | 3242 | 484 | 62 |
| ground（仅地面拟合） | 922 | 0 | 45824 | 1608/1634 (98.4%) | 1972 | 433 | 60 |
| **full（生产=圆柱+地面）** | **912** | **2805** | **45824** | **1608/1634 (98.4%)** | **1962** | **433** | **60** |
| full + 投影 min_height=0.02 m | 912 | 2805 | 45824 | 1608/1634 | **21** | 348 | 60 |
| full + 投影 min_height=0.03 m | 912 | 2805 | 45824 | 1608/1634 | 0 | 336 | 59 |
| full + 3 帧命中阈值 | 912 | 2805 | 45824 | 1608/1634 | 1104 | 329 | 51 |

- 仅本体圆柱几乎没有改善地面误标障（3247→3242）；生产地面拟合（`ground_mask`）贡献主要收益，
  自由区虚假占据格 3247→1962（−39.6%），矮物点保留 98.4%、矮物地图格 62→60（−3.2%），
  同时墙面格 484→433（−10.5%，部分贴地墙面点被地面拟合吸走）。
- **单变量候选**：仅把映射投影高度下限从 −0.35 m 改到 +0.02 m，虚假占据格 1962→21（−98.9%），
  80 mm 矮物点/格完全保留（60 格不变），代价是墙面格再降到 348（−19.6%）；
  该改动会丢掉低于 2 cm 的障碍物（生产 `test_ground.py` 保留 10/20 mm 顶面的约束），
  因此只作为仿真结论记录，**未写入生产 `nav2_params.yaml`**。
- 多帧命中阈值 3 帧/5 帧虽能减少虚假占据，但墙面格和矮物格损失过大（3 帧时 329/51、5 帧时 281/45），
  不建议作为主方案。

### 3.3 位姿/TF 延迟与时间戳预测单变量（map_shift P95 / 最大）

| 工况 | 延迟 0 ms | 延迟 40 ms | 延迟 80 ms | 40 ms+预测 | 80 ms+预测 |
|---|---:|---:|---:|---:|---:|
| spin 0 | 22.8 / 26.3 mm | 29.9 / 33.8 mm | 37.7 / 40.9 mm | 23.6 / 29.2 mm | 24.5 / 31.7 mm |
| spin 3 rad/s（云台 3 rad/s 限速） | 28.0 / 34.4 mm | 35.8 / 41.2 mm | 43.2 / 49.0 mm | **28.7 / 39.2 mm** | **30.4 / 42.3 mm** |
| spin 3 rad/s（云台 0.8 rad/s 限速） | 37.8 / 55.9 mm | 514.5 / 555.6 mm | 1025.1 / 1095.9 mm | **44.8 / 96.7 mm** | **50.5 / 179.0 mm** |

- 云台能稳住光轴时，位姿延迟影响很小；加上静止/低动态补偿后，40/80 ms 延迟用常速度外推
  可把偏移压到接近 0 ms 基线（spin3：35.8→28.7 mm、43.2→30.4 mm）。
- 当云台失速、光轴随机体转动时，同样 40/80 ms 延迟会把地图偏移放大到 0.51/1.03 m；
  时间戳预测单变量把 P95 降到 44.8/50.5 mm（−91%/−95%），但最大偏移仍有 96.7/179.0 mm，
  说明**首选仍是保证云台速率≥自转速率**，时间戳预测可作为 TF 延迟的二级兜底。

## 4. 小陀螺 3 rad/s 下 MPPI 导航与避障（云台独立控制）

场景：parallel（近墙直行）、inner（内角）、outer（外角）、obstacle（路径上放障碍物，
需绕行）。自转固定 3 rad/s，速度上限 0.30 m/s，40 ms 位姿延迟，云台独立跟踪路径切线。
每个变量只改一项；`spin3_mppi.csv` 为 36 组完整结果。

| 变体 | 通过场景 | 速度方向误差 P95 最差 | 方向变化 P95 最差（/50 ms） | 说明 |
|---|---:|---:|---:|---|
| off（不自转） | 1/4 | 5.13° | 7.18° | 未平滑指令本身有抖动 |
| base（3 rad/s，无补偿） | 0/4 | 14.56° | 5.02° | 相位未补偿，方向误差最大 |
| fix（仅 --predict） | 1/4 | 5.26° | 7.20° | 方向误差降下来了，但修正抖动变大 |
| sync（predict+discrete） | 1/4 | 5.68° | 7.18° | 离散中点下方向误差仍紧贴阈值 |
| live（逐步关节更新） | 1/4 | 5.13° | 7.18° | 同 off，方向变化超 5° |
| smooth（predict+discrete+α0.3） | **4/4** | 3.94° | 4.79° | 速度平滑抑制抖振后全过 |
| curve（同 smooth+自转曲线） | **4/4** | 3.93° | 4.71° | 与 smooth 接近 |
| livef（live+α0.3） | **4/4** | 3.45° | 4.75° | 最终推荐，速度方向误差最优 |
| livec（live+α0.3+曲线） | **4/4** | 3.45° | 4.75° | 与 livef 同量级 |

最终 `livef` 四场景指标（全部 settled）：

| 场景 | 到点误差 | 最小净距 | 横向偏差 P95 | 路径峰值速度 | 云台轴线误差 P95 | 速度方向 P95 | 方向变化 P95 |
|---|---:|---:|---:|---:|---:|---:|---:|
| parallel | 17.9 mm | 0.150 m | 0.136 m | 0.2997 m/s | 0.00° | 3.32° | 4.58° |
| inner | 17.6 mm | 0.150 m | 0.138 m | 0.2998 m/s | 2.78° | 3.40° | 4.63° |
| outer | 18.8 mm | 0.150 m | 0.137 m | 0.3000 m/s | 2.65° | 3.45° | 4.75° |
| obstacle | 17.9 mm | 0.150 m | 0.516 m（绕行） | 0.3000 m/s | 0.00° | 1.77° | 2.50° |

- 所有通过组线速度峰值均 ≤0.300 m/s（继电器限模 0.30×0.70 后送达命令仍受 MPPI/平滑器约束），
  `wz_max` 实测 3.000–3.001 rad/s，到点后速度归零并保持 10 帧静止判定。
- obstacle 场景路径直穿障碍区（2D 路径与障碍重叠），MPPI 依靠代价地图向左侧绕行，
  横向偏差 P95 0.516 m，最小车身净距保持 0.150 m，说明 3 rad/s 自转下仍能保持避障。
- **云台速率敏感性**：把 `--gimbal-max-rate` 降到 3.0（联合关节限幅）时，`livef` 在
  parallel/inner/obstacle 仍通过（轴线误差 P95 0.78°/2.78°/0.78°），但 outer 右转场景
  轴线误差 90.78°：底盘 +3 rad/s 时关节负向已被 −3 rad/s 饱和，无法再产生负向世界角速度。
  若实车云台实际能力不能超过自转速率，需要选择与转弯方向匹配的自转方向或提高云台相对速率。

## 5. 复现与测试

```bash
cd pb2025_nav_bringup/config/simulation/wall_lab
source /opt/ros/humble/setup.bash
source ~/ros_ws/pb2025_loopback_ws/diagnostics/live_20261212/replay/install/local_setup.bash
cmake -S . -B /tmp/spin3-build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/spin3-build -j2
export WALL_BUILD=/tmp/spin3-build
python3 -m pytest -q test_wall.py test_spin_nav.py test_slam_map.py
# SLAM 闭环（约 20 s/次，域 180-199，独立 IGN_PARTITION）
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=197 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=$WALL_BUILD IGN_IP=127.0.0.1 IGN_PARTITION=spin3_slam
BAG=~/ros_ws/pb2025_loopback_ws/diagnostics/jetson_static_20261209_214830/bag/bag_0.db3
LIO=~/ros_ws/pb2025_loopback_ws/diagnostics/live_20261212/replay/install/point_lio/lib/point_lio/pointlio_mapping
python3 slam_spin.py --out /tmp/slam-spin3 --frames 300 --spin-rate 3 --bag "$BAG" --lio "$LIO"
# MPPI 3 rad/s 矩阵（36 组，约 95 s）
python3 spin3_matrix.py /tmp/spin3-mppi --domain 182
```

- 测试：`wall_lab` 23 项通过（`test_wall.py`、`test_spin_nav.py`、`test_slam_map.py`）；
  生产 `tools/navigation_diagnostics` 76 项未受影响、全部通过。
- 本机 Gazebo Fortress 6.17.1、Nav2 1.1.20、Point-LIO 回放二进制来自 `live_20261212/replay`。
- 结论仅覆盖本仿真模型与 80 mm 矮物、单种子；不改生产启动配置与实车参数。
  后续实车必须先解决云台速率≥3 rad/s、确认固件分支合并基线，并在专用拐角形围挡场地
  按“报备动作参数与急停/归零条件 → 断使能检查 → 低速单项 → 异常立即归零”推进。
