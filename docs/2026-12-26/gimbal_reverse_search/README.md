# 2026-12-26 导航 + 自瞄云台反向巡敌：本机仿真定位影响检查

本机 x86 Gazebo Fortress 隔离仿真，使用真实静态录包射线、真实 Point-LIO 回放二进制和
真实 Nav2/fake_vel_transform/chassis_drive 链路；ROS domain 190–199、独立 IGN partition；
未连接实车/Jetson，未向任何实车话题发布速度，未控制摩擦轮/拨弹。

## 1. 仿真改动

- `pb2025_nav_bringup/config/simulation/wall_lab/slam_spin.py`
  - 新增 `--gimbal-mode {tangent,hold,reverse-search}`。
  - `reverse-search` 在底盘正转 `spin_rate` 时让云台**世界 yaw** 以 `-gimbal_search_rate`
    旋转（默认 `2π/4 = 1.5708 rad/s`，4 s/圈，与 `Searcher` 相反方向），关节需求约
    `-1.57 - 3 = -4.57 rad/s`；记录实际关节/世界角速度和扫描轨迹。
- `pb2025_nav_bringup/config/simulation/wall_lab/full_chain_lab.py`
  - 新增 `--gimbal-search-rate`：目标发出后禁用 `lidar_axis_controller`，云台按上述反向
    世界角速度扫描；用于检查 Nav2/速度链对云台反向扫描的鲁棒性。
- 原始输出在 `raw/`，汇总见 `cases.csv`、`fullchain_path_summary.csv`。

## 2. Point-LIO 定位与地图配准（`slam_spin.py`，`low` 场景，300 帧，seed 42）

`full` 过滤/40 ms 位姿延迟为主列；位置误差为相对 Gazebo 真值，`lost` 为 Point-LIO
无输出帧，`map_shift` 为延迟位姿配准相对真值位姿的 95 分位/最大值。

| 工况 | 底盘 spin (rad/s) | 云台世界角速度 (rad/s) | 关节角速度均值 (rad/s) | lost / max gap ms | 位置 P95 / max (mm) | 航向 P95 (°) | map shift 95/max @0 ms | @40 ms | @80 ms | @40 ms 预测 | @80 ms 预测 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 3 rad/s，云台保持世界朝向 | 3.0 | 0.00 | -2.94 | 0 / 51.85 | 29.1 / 39.5 | 0.262 | 32.0 / 42.8 | 39.9 / 49.9 | 47.9 / 56.5 | 32.4 / 44.1 | 33.3 / 48.9 |
| 3 rad/s，云台跟踪路径切线（旧基线） | 3.0 | 0.00 | -2.94 | 0 / 51.89 | 25.7 / 31.1 | 0.208 | 28.0 / 34.4 | 35.8 / 41.2 | 43.2 / 49.0 | 28.7 / 39.2 | 30.4 / 42.3 |
| 3 rad/s，**反向巡敌** | 3.0 | -1.57 | -4.51（最小 -4.57） | 0 / 51.88 | 24.2 / 36.6 | 0.314 | 29.7 / 39.0 | **383.2 / 415.7** | **756.3 / 801.4** | 35.8 / 324.6 | 36.5 / 500.3 |
| 0 rad/s，**仅云台反向巡敌** | 0.0 | -1.57 | -1.57 | 0 / 51.87 | 21.3 / 27.3 | 0.310 | 27.1 / 38.8 | **387.6 / 432.5** | **764.4 / 815.6** | 31.4 / 330.6 | 29.7 / 508.4 |

结果：
- **Point-LIO 本体没有丢定位**：四种工况均 0 lost、最大消息间隔约 51.9 ms、位置 P95
  21–29 mm、航向 P95 0.21–0.31°；反向巡敌没有使 Point-LIO 发散或断流。
- **地图/扫描配准在延迟位姿下严重错位**：反向巡敌 + 40 ms 延迟，map shift P95 达
  **383 mm**（最大 416 mm）；80 ms 达 **756 mm**（最大 801 mm）。0 ms 时仅 30 mm。
- `spin=0` 仅云台反向扫时结果几乎相同（388 / 764 mm），而云台保持/跟踪切线时只
  36–40 mm（40 ms）。因此不是底盘小陀螺直接造成，而是
  **云台世界 yaw 以 1.57 rad/s 连续转动 × 位姿/TF 延迟**：40 ms × 1.57 rad/s ≈ 3.6°，
  在 5 m 量级距离上正好对应约 0.3 m 的配准偏移。
- 时间戳预测可把 95 分位压回约 36 mm，但瞬态最大仍有 0.32–0.50 m（不能只靠预测
  掩盖时间戳不对齐）。

## 3. 生产 TF 链对应关系与推测根因

- 生产 `sensor_scan_generation.cpp` 中 `TF_QUERY_BACKOFF_NS = 40 ms`：查询
  `front_mid360 -> base_footprint` 时固定回退 40 ms 取云台关节角。反向巡敌时关节
  相对底盘约 `-4.57 rad/s`，40 ms 关节滞后对应约 **10.5°** 的底盘/云台角偏差；
  云台保持世界朝向（spin 3）时关节约 `-3 rad/s`，对应约 6.9°。反向巡敌把该延迟
  误差放大约 1.5 倍，并且云台世界 yaw 本身也在转动（1.57 rad/s）。
- 若下游配准/建图使用延迟的云台姿态或扫描时间戳未对齐，就会得到本仿真中的
  0.38 m（40 ms）/0.76 m（80 ms）地图重影；这足以表现为地图漂移、代价地图障碍
  位置扭曲和导航“歪歪扭扭”，而不一定是 Point-LIO 断流。

## 4. 全链路导航仿真（`full_chain_lab.py`，`open` 场景，预建地图）

该脚本使用仿真真值 odom/TF 作为定位基准（未运行真实 small_gicp，故只能验证导航
执行层，不等于真实重定位）；`b9` profile、0.30 m/s、spin 3、gimbal max 10、seed 42。
`odom_delay_ms=40` 同时延迟 odom/TF 时间戳，作为 TF 延迟敏感性对照。全部组均
`action_status=4`、`pass=true`、`localization_pass=true`；路径横向偏差（直线 y=0）：

| 工况 | fake base 模式 | max |y| (m) | P95 |y| (m) | 绕行比 |
|---|---|---:|---:|---:|
| 云台保持 | chassis | 0.120 | 0.106 | 1.0098 |
| 反向巡敌 | chassis | 0.137 | 0.122 | 1.0116 |
| 反向巡敌 + 40 ms | chassis | 0.221 | 0.214 | 1.0218 |
| 云台保持 + 40 ms | chassis | 0.167 | 0.152 | 1.0140 |
| 云台保持 | gimbal | 0.033 | 0.033 | 1.0011 |
| 反向巡敌 | gimbal | 0.071 | 0.068 | 1.0075 |
| 反向巡敌 + 40 ms | gimbal | 0.096 | 0.089 | 1.0086 |
| 云台保持 + 40 ms | gimbal | 0.033 | 0.032 | 1.0010 |

结论：在无真实重定位误差的简化全链中，反向巡敌本身不会使导航失败；`gimbal` 基准
帧下反向巡敌把横向偏差从 3.3 cm 放大到 6.8 cm，叠加 40 ms 延迟到 8.9 cm（约 2–3 倍），
但未达到“丢定位”（本地化层依然是真值）。要复现实车“丢定位/歪扭”，必须把真实
Point-LIO → small_gicp/scan 匹配或真实 TF 关节回退引入闭环，或等实车有电后录
`/sensor_scan_generation`、TF、`/odometry`、`map->odom`、`/plan` 与真实里程计对照。

## 5. 下一步建议

1. 修正 `sensor_scan_generation` 的时间对齐：精确查询扫描/里程计时间戳，失败时按
   关节角速度外推（最多 50 ms），不要固定回退 40 ms；验证反向巡敌 + 3 rad/s 下
   `odom->base_footprint` 关节滞后误差是否从 ~10.5° 降到 <1°。
2. 对地图/重定位使用的扫描姿态按时间戳做预测，避免延迟云台 yaw 直接旋点云；
   仿真预测组把 40/80 ms map shift P95 从 383/756 mm 降到 36 mm 量级。
3. 实车有电后先原地对比“云台保持 vs 反向巡敌”各 10 s，录 `/sensor_scan_generation`
   日志、TF `odom->base_footprint`/`gimbal_yaw`、`/odometry`、`/plan`、`map->odom`
   与真值/里程计；再决定是否修改 TF 时间戳或云台扫描期间导航策略。

## 复现（摘要）

- Point-LIO：见 `raw/spin3_reverse_search/` 等目录；核心命令：
  `python3 slam_spin.py --out <dir> --scene low --spin-rate 3 --frames 300 --gimbal-mode reverse-search --gimbal-search-rate 1.57079632679 --gimbal-max-rate 10 ...`
- 全链路：`full_chain_lab.py --scene open --localization-map open_map.yaml --nav-profile b9 --terrain-layer off --fake-base-mode gimbal --spin-rate 3 --max-total-wz 3 --gimbal-search-rate 1.57079632679 ...`
- 环境：`source /opt/ros/humble/setup.bash`，叠加本地构建的 `goal_approach_controller`/`fake_vel_transform`；
  `WALL_BUILD` 指向本机 `libarena.so` 构建目录；`ROS_LOCALHOST_ONLY=1`、独立 `ROS_DOMAIN_ID` 与 `IGN_PARTITION`。
