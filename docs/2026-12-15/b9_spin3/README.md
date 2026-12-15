# b9a4718 避障基线 + 导航中独立 3 rad/s 自转 · 2026-12-15

本文件记录以 `b9a4718`（实车反馈“丝滑避障”版本）的导航配置为参考，在隔离工作树
`sim/b9-spin3` 上做的第一轮生产全链路仿真。仅在独立 ROS domain、独立 Gazebo
partition 内运行，未连接实车、未打开串口、未修改或下发实车速度。

## 1. 参考版本关键差异

对比 `/tmp/session_export_20261215_180918.json` 与 `b9a4718`：

| 项目 | b9a4718 成功版本 | 后续版本 f29a1e2 |
|---|---|---|
| MPPI 采样 | 600 × 30 步（1.5 s） | 300 × 25 步（1.25 s） |
| MPPI 速度上限 | 0.80 / 1.00 m/s | 0.30 / 0.30 m/s |
| 速度平滑器 | 在最终速度链路中 | 被绕过 |
| 局部/全局障碍源 | `terrain_map` / `terrain_map_ext`（IntensityVoxelLayer） | 节点关闭且层被替换为 static+inflation |
| 到点容差 | 0.15 m | 0.035 m |
| 膨胀半径 | 0.70 m | 0.65 m |
| Nav2 基准帧 | `gimbal_yaw_fake` | `base_footprint` |

本次 `full_chain_lab.py` 新增 `--nav-profile b9`：保持当前自滤、SLAM、grid_margin、
底盘补偿等后续工程修复不变，仅恢复上述 b9 导航配置，并限制为 0.40 m/s 量级：
MPPI `600×30`、速度上限 0.40 m/s、速度平滑器重新进入最终链路、`gimbal_yaw_fake`
基准、`terrain_analysis`/`terrain_analysis_ext` 与
`pb_nav2_plugins::IntensityVoxelLayer`，自转由 `chassis_drive` 独立注入
`spin_rate=3.0, max_total_wz=3.0`。

## 2. 首轮闭环结果

共同设置：`seed=42`、`filter=full`、`min_height=-0.35`、`spin_rate=3.0`、
`max_total_wz=3.0`、`gimbal_max_rate=8.0`、`scan_stride=16`、`slam_min_travel=0`、
`slam_min_heading=0`、`linear_limit=0.40`。

| 场景 / 组 | action | 终点误差 m | 实际速度峰值 m/s | 实际 wz 峰值 rad/s | 净距 m | 绕行比 | 局部 lethal 格 | 全局 lethal 格 | 通过 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `chain_obstacle`，terrain on（b9） | 4 | 0.1275 | 0.3835 | 3.0115 | 0.150 | 1.123 | 598 | 1434 | True |
| `chain_obstacle`，terrain off | 4 | 0.1281 | 0.3836 | 3.0082 | 0.150 | 1.132 | 417 | 984 | True |
| `low_chain`，terrain on | 4 | 0.1263 | 0.3835 | 3.0113 | 0.150 | 1.038 | 472 | 1655 | True |
| `chain_outer`，terrain on | 4 | 0.1291 | 0.3834 | 3.0029 | 0.150 | 1.017 | 262 | 1291 | True |

所有运行均到达并停稳；`odom` 最大间隔/年龄满足 125 ms；云台轴线稳态误差
`chain_outer` 为 22.30°（`gimbal_max_rate=8`）。

### 2.1 单变量：terrain layer 开/关（`chain_obstacle`）

- 开：局部 lethal `598`，全局 lethal `1434`，绕行比 `1.1226`，加速度 P95 `0.762 m/s²`，
  相邻速度变化 P95 `0.0434 m/s`；
- 关：局部 lethal `417`，全局 lethal `984`，绕行比 `1.1322`，加速度 P95 `1.030 m/s²`，
  相邻速度变化 P95 `0.0609 m/s`。

terrain 点云层确实对局部/全局代价地图产生贡献，并在本轮单变量中使绕行比更小、
速度变化更平滑。

### 2.2 对齐/链路确认

- `fake_vel_transform` 输入为 `cmd_vel_nav2_result`（平滑器输出），输出 `/cmd_vel_raw`；
- `velocity_smoother` 输出进入最终速度链，非绕过状态；
- `chassis_drive` 的云台系→车体系 `R(+q)` 补偿保持默认开启，符合当前固件
  `CHASSIS_USB_FRAME_ROTATE=0`；
- `terrain_analysis` / `terrain_analysis_ext` 由 `/registered_scan` 与仿真
  `/lidar_odometry` 驱动，局部/全局代价地图加载 `pb_nav2_plugins::IntensityVoxelLayer`。

## 3. 构建与复现

```bash
out=$(mktemp -d /tmp/b9-spin3-ros.XXXXXX)
source /opt/ros/humble/setup.bash
colcon --log-base "$out/log" build \
  --base-paths /home/whiper/ros_ws/.worktrees/fullchain \
               /home/whiper/ros_ws/cod_-rm2026_-navigation_kaiwu/src/pb_nav2_plugins \
  --packages-select pb_nav2_plugins terrain_analysis terrain_analysis_ext \
                   fake_vel_transform goal_approach_controller \
  --build-base "$out/build" --install-base "$out/install" \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cmake -S pb2025_nav_bringup/config/simulation/wall_lab -B "$out/native" -DCMAKE_BUILD_TYPE=Release
cmake --build "$out/native" -j2
source "$out/install/local_setup.bash"
cd pb2025_nav_bringup/config/simulation/wall_lab
WALL_BUILD="$out/native" IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$out/native" \
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=144 IGN_IP=127.0.0.1 IGN_PARTITION=b9spin \
python3 -u full_chain_lab.py --out /tmp/b9-run \
  --scene chain_obstacle --nav-profile b9 --linear-limit 0.40 \
  --filter full --min-height -0.35 --spin-rate 3 --max-total-wz 3 \
  --gimbal-max-rate 8 --scan-noise-scale 0 --scan-stride 16 \
  --slam-min-travel 0 --slam-min-heading 0 --goal-distance 2.8 \
  --max-trial-s 16 --goal-timeout-s 14 \
  --bag /home/whiper/ros_ws/pb2025_loopback_ws/diagnostics/jetson_static_20261209_214830/bag/bag_0.db3
```

已归档原始摘要：
`chain_obstacle_terrain_on_summary.json`、`chain_obstacle_terrain_off_summary.json`、
`low_chain_terrain_on_summary.json`、`chain_outer_terrain_on_summary.json`。

## 4. 边界与下一步

- 本轮是单一随机种子、四个场景的单次仿真结果，不能代替实车验收；尚未修改实车
  发布目录、`start_nav.sh`、生产 `nav2_params.yaml`/`mppi_chassis.yaml` 默认配置或下位机。
- 下一步单变量建议：
  1. `b9` profile 下重复多 seed，确认地形层与平滑器的稳定性；
  2. 在 `b9` profile 下扫描 smoother `max_accel/decel`（0.8 vs 1.5 vs 4.5）与
     `xy_goal_tolerance`（0.035 vs 0.055 vs 0.15）对手感/到点权衡；
  3. 动态障碍物或障碍突然出现场景下比较 terrain 开/关；
  4. 若决定部署到实车，需先将上述配置固化进 release 的
     `nav2_params.yaml`/`mppi_chassis.yaml` 与启动脚本（含 `use_terrain:=True`、
     预检输入话题校验），并按实车安全红线单独报备测试动作、限幅与急停/归零条件。
