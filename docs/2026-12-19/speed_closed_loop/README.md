# 2026-12-19 场景限速与动态障碍闭环仿真首轮

本轮只在隔离本机 ROS domain / Gazebo partition 中运行，未连接 Jetson、未打开串口、未向实车发送任何速度或模式指令。Jetson 当前离线，release 对齐基于关机前可核对的当前值；仍需后续开机核对完整安装快照。

## 1. 新增能力

- `tools/context_speed_limiter.py`：规则限速核心与轻量 rclpy 节点：
  - 静态地图占据格距离变换净空（未知格不当作物理墙）；
  - `/obstacle_scan` 前向走廊障碍距离与制动包络；
  - `/plan` 前瞻曲率限速；
  - `NavigateToPose` feedback `number_of_recoveries` 自救低速档；
  - 离散档位选择、升档保持/滞回、加减速斜坡、障碍/自救硬上限与失效归零。
- `wall_lab/scene.py`、`arena.cpp`、`native.py`、`full_chain_lab.py`：
  - 新增 `open` 场景（使用真实静态录包可见的西向扇区，避免进入盲区）；
  - 动态障碍盒同时进入 Gazebo 位姿命令和雷达射线求交；
  - 记录动态净空、碰撞计数并支持 crossing/headon/stop 场景；
  - 新增 `release` profile 与限速节点接入（`cmd_vel_nav2_result -> cmd_vel_speed_limited -> fake_vel_transform`）。
- 构建：隔离目录 `/tmp/speed-ros.goahC9` 构建 `pb_nav2_plugins`、`terrain_analysis`、`terrain_analysis_ext`、
  `fake_vel_transform`、`goal_approach_controller`；原生库位于 `/tmp/wallbuild.*`。

## 2. 单元测试

```text
python3 -m pytest tools/navigation_diagnostics/test_speed_limiter.py -q  -> 6 passed
WALL_BUILD=<tmp> python3 -m pytest pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py -q -> 11 passed
```

## 3. 闭环运行结果

运行环境统一：`ROS_LOCALHOST_ONLY=1`、独立 `ROS_DOMAIN_ID`、`IGN_IP=127.0.0.1`、独立 `IGN_PARTITION`；
`--bag /home/whiper/ros_ws/pb2025_loopback_ws/diagnostics/jetson_static_20261209_214830/bag/bag_0.db3`；
`--filter full --spin-rate 3 --max-total-wz 3 --gimbal-max-rate 8 --scan-noise-scale 0 --scan-stride 16
--slam-min-travel 0 --slam-min-heading 0 --seed 42 --goal-distance 3.5`。

| 运行 | 场景 / 参数 | pass | action | 到点误差 m | 实际速度峰值 m/s | 最小净空 m | 最小动态净空 m | 动态碰撞 | 时长 s |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `base_open5` | open，release，`--linear-limit 0.40`，含限速 | True | 4 | 0.130 | 0.3835 | 2.023 | — | 0 | 14.79 |
| `open_fast` | open，release，`--linear-limit 2.0`，含限速 | True | 4 | 0.131 | 1.6316 | 2.069 | — | 0 | 9.41 |
| `dyn_cross2` | open，release，`--linear-limit 0.80`，crossing speed 0.5 start 0（建图模式，旧） | False | None（超时） | 3.018 | 0.7657 | 1.499 | 0.417 | 0 | 19.97 |

## 3.1 预建地图 + 不建图导航模式复测

为消除动态障碍写入 SLAM 静态地图造成的“幽灵障碍”，`full_chain_lab.py` 增加
`--localization-map <map.yaml>`：
- 跳过 `slam_toolbox` 与 `grid_margin`，启动 `map_server` 加载静态地图；
- 全局/局部静态层统一使用 `/map`；
- 仍使用仿真真值 odom/TF 作为定位基准（未运行生产 `small_gicp`，本地未构建该包）；
- 其余感知、自转、规则限速和动态障碍链路不变。

仿真 `open` 场地使用的预建静态地图为 `wall_lab/open_map.yaml` / `open_map.pgm`
（由 `open` 场景围墙几何离线生成，分辨率 0.05 m，262×262）。

| 运行 | 场景 / 参数 | pass | action | 到点误差 m | 实际速度峰值 m/s | 最小净空 m | 最小动态净空 m | 动态碰撞 | 时长 s |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `base_local2` | open，静态地图，release，`--linear-limit 0.40` | True | 4 | 0.133 | 0.3835 | 2.059 | — | 0 | 15.97 |
| `open_fast_local` | open，静态地图，release，`--linear-limit 2.0` | True | 4 | 0.131 | 1.5742 | 1.921 | — | 0 | 8.64 |
| `dyn_cross_local4` | open，静态地图，release，`--linear-limit 0.80`，crossing speed 0.5 start 0 | True | 4 | 0.131 | 0.7671 | 1.389 | 0.227 | 0 | 21.92 |

结论：切到预建地图/不建图模式后，动态横穿场景完整通过：规则限速层在约 2 s 因障碍
降到零速停车让行，障碍通过后恢复并绕行到点；最小动态净空 0.227 m，无碰撞。同时将
障碍停车阈值提高到 `obstacle_stop=0.75 m`、预测余量 `obstacle_margin=0.45 m`，并
修复曲率计算受规划路径采样抖动影响的问题（改为沿路径 0.2 m 重采样后计算转角曲率）。

关键观察：

1. `base_open5` 与 `open_fast` 均完成到点并停稳；`open_fast` 的命令速度上限 2.0 m/s 下，受
   3.5 m 路径、起步斜坡、弯道/到点减速和执行器 `plant_translation_gain` 影响，实际峰值达到
   1.63 m/s，比 0.40 m/s 基线用时缩短约 36%。
2. `dyn_cross2` 中障碍从侧方横穿时，限速节点在约 2 s 将输出限速降到 0.15 m/s；全程无碰撞，
   最小动态净空 0.417 m（高于 0.10 m 门槛，`dynamic_ok=true`）。但导航在 20 s 内未到点，
   最终停在 x≈-1.0 附近慢速绕行。
3. 动态障碍测试暴露出一个需要下一轮处理的现象：当前仿真仍走 SLAM 建图/mapping 配置，
   动态障碍点会进入静态 `/map` 并成为“幽灵障碍”，使规划路径、地图净空和限速层一起降速，
   导致机器人长期低速绕行超时。规则限速层本身已按预期响应，但闭环要完成到点需要：
   - 明确动态障碍感知/清除或使用先验地图定位模式验证；
   - 复核限速层的曲率/净空判定，避免对正常弯道或地图残影过度降速；
   - 用更大 max-trial 预算或多组种子观察是否最终到达。
4. 当前 `release` profile 已对齐已知 release 参数（MPPI 600×30、±0.40、`gimbal_yaw_fake`、
   smoother ±0.40/±4.5、膨胀 0.65/3.0、terrain/intensity layer、3 rad/s 自转），但因 Jetson 关机，
   尚未与 release 安装目录逐文件核对；开放场景使用仿真适配 `--min-height 0.05` 以避免合成
   精确 z=0 地面点在旧自滤地面拟合中的残留，生产配置未修改。

## 4. 复现命令

```bash
# 示例：先启动隔离 ROS 构建环境
source /opt/ros/humble/setup.bash
source /home/whiper/ws_livox/install/local_setup.bash
source /tmp/speed-ros.goahC9/install/local_setup.bash
export WALL_BUILD=<native-build-dir>
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$WALL_BUILD"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=199 IGN_IP=127.0.0.1 IGN_PARTITION=speedrun

cd pb2025_nav_bringup/config/simulation/wall_lab
python3 -u full_chain_lab.py --out /tmp/speed_runs/repro_open \
  --scene open --localization-map open_map.yaml \
  --nav-profile release --linear-limit 0.40 --use-speed-limiter \
  --goal-distance 3.5 --max-trial-s 25 --goal-timeout-s 20 --filter full \
  --min-height 0.05 --spin-rate 3 --max-total-wz 3 --gimbal-max-rate 8 \
  --scan-noise-scale 0 --scan-stride 16 --slam-min-travel 0 --slam-min-heading 0 \
  --seed 42 --bag /home/whiper/ros_ws/pb2025_loopback_ws/diagnostics/jetson_static_20261209_214830/bag/bag_0.db3
```

动态障碍将 `--linear-limit 0.80` 改为
`--dynamic-scenario crossing --dynamic-speed 0.5 --dynamic-start 0.0`。

## 5. 参数搜索、档位调整与离散档位 RL 试验

### 5.1 规则参数与安全逻辑改进

为支持批量闭环搜索，`full_chain_lab.py` 增加限速节点参数命令行（`--speed-accel-rate`、
`--speed-upshift-hold`、`--speed-lat-accel`、`--speed-obstacle-stop`、`--speed-obstacle-decel`、
`--speed-corridor-half` 等）和 `--speed-policy <json>`；新增 `speed_eval.py` 可直接并行运行多场景。

重要修复与候选参数：

- 障碍制动曲线改为以 `obstacle_stop` 为锚点的连续包络
  `v <= sqrt(2 * obstacle_decel * (d - obstacle_stop))`，消除到达停车半径前速度上限跳变；
- 基于预建静态地图过滤已知墙体/静态障碍，只把未在静态地图中的实时点作为动态障碍层输入；
- 候选规则参数（`d5`）：
  `accel_rate=4.0, decel_rate=4.0, upshift_hold=0.15, lat_accel=2.5,
  narrow_clearance=0.45, open_clearance=1.2, obstacle_stop=1.1,
  obstacle_decel=3.0, corridor_half=1.2`。

在预建地图、不建图模式下，`linear_limit=2.0` 的闭环对照（同 seed 42）：

| 场景 / 组 | pass | 时长 s | 实际峰值 m/s | 最小净空 m | 最小动态净空 m |
|---|---|---:|---:|---:|---:|
| `base_open`（默认规则参数） | True | 7.91 | 1.633 | 2.021 | — |
| `d5_open`（候选规则参数） | True | 6.99 | 1.813 | 1.966 | — |
| `base_corner` | True | 9.70 | 0.479 | 0.150 | — |
| `d5_corner` | True | 6.70 | 1.144 | 0.150 | — |
| `base_dyn`（默认规则参数） | False | 20.69 | 1.195 | 1.302 | 0.030（碰撞） |
| `d5_dyn`（候选规则参数） | True | 16.99 | 1.359 | 1.387 | 0.371 |
| `d5_obstacle` | False | 11.26 | 0.479 | 0.042 | — |

`d5_obstacle` 已到点（action=4），但规划/跟踪在静态障碍拐角处最小净空 0.042 m，
低于既有 0.05 m 门槛，暂不视为通过；后续需要单独复核该场景的路径与代价地图设置。

### 5.2 离散档位梯子对比

对比默认档位 `0.15/0.3/0.5/0.8/1.2/1.6/2.0` 与备选档位
`0.2/0.4/0.7/1.0/1.4/1.8/2.0`（均保留 0 停车档），候选参数 `d5` 下：

| 档位组 | open 时长 s | corner 时长 s | dyn_cross 时长 s / 动态净空 m |
|---|---:|---:|---:|
| 默认档位 + d5 | 6.99 | 6.70 | 16.99 / 0.371 |
| 备选档位 + d5 | 6.75 | 6.49 | 16.99 / 0.393 |

备选档位在 open/corner 略快、动态净空略大；作为下一轮候选档位保留，尚未固化到实车。

### 5.3 离散档位 RL（表格 Q-learning）

新增 `rl_speed_train.py`：在本机轻量路径跟随代理环境中训练表格 Q-learning，状态为
`clearance / obstacle_distance / curvature` 的离散分箱，动作为 8 个离散速度档位（含 0），
奖励包含前进进度、时间、动态净空风险与碰撞惩罚；训练 12000 episode，按代理评估选最优
checkpoint（episode 8500），导出 12 个状态的查表策略
`docs/2026-12-19/speed_closed_loop/rl_policy.json`。

代理评估最优 checkpoint：open 2.1 s/峰值 2.0 m/s，corner 1.6 s/峰值 2.0 m/s，
dyn_cross 7.3 s、最小动态净空 0.195 m，均成功无碰撞。将同一策略通过
`context_speed_limiter.py --speed-policy` 接入完整 ROS/Gazebo 闭环（参数同上 `d5`）验证：

| 运行 | pass | action | 时长 s | 终点误差 m | 实际峰值 m/s | 最小净空 m | 最小动态净空 m |
|---|---|---:|---:|---:|---:|---:|---:|
| `rl_open` | True | 4 | 6.60 | 0.129 | 1.773 | 2.059 | — |
| `rl_corner` | True | 4 | 5.88 | 0.124 | 1.212 | 0.150 | — |
| `rl_dyn` | True | 4 | 18.06 | 0.131 | 1.150 | 1.549 | 0.537 |

结果：RL 查表策略在完整闭环中三个场景均通过；相较 `d5` 规则基线，open/corner 耗时略降
（6.60 vs 6.99 s、5.88 vs 6.70 s），动态场景更保守（18.06 vs 16.99 s，动态净空 0.537 vs 0.371 m）。
这说明离散档位 RL 路线可运行，但当前代理状态分箱较粗、训练样本与场景覆盖有限，尚不能稳定
全面超过调参后的规则层；下一步可扩充状态特征/训练场景并做多随机种子对照。

### 5.4 测试与边界

- `pytest tools/navigation_diagnostics/test_speed_limiter.py -q`：9 项通过；
- `wall_lab` 测试：12 项通过；
- 新增 `make_scene_map.py` 生成 `chain_outer_map`、`chain_obstacle_map`、`low_chain_map`
  预建静态地图，用于不建图场景回归；
- 本轮仍只在仿真，不修改实车默认参数、`start_nav.sh`、Jetson 发布目录或固件。

## 6. 细化 RL 状态特征/分箱与多随机种子复测

### 6.1 状态特征与分箱

`context_speed_limiter.py` 与 `rl_speed_train.py` 同步细化为 6 个连续特征的离散分箱：

| 特征 | 分箱边界 |
|---|---|
| `clearance` 净空 | `0.4, 0.6, 0.85, 1.15, 1.5, 2.0, 2.5` |
| `obstacle_distance` 走廊障碍距离 | `0.55, 0.8, 1.1, 1.5, 2.0, 2.6, 3.5` |
| `curvature` 路径曲率 | `0.25, 0.5, 0.9, 1.4, 2.2, 3.2` |
| `goal_distance` 沿路径剩余距离 | `0.4, 0.8, 1.3, 2.0, 2.8, 3.4` |
| `speed` 当前速度 | `0.15, 0.4, 0.7, 1.0, 1.4, 1.7` |
| `obstacle_lateral` 动态障碍前向 3 m 内最小横向间距 | `0.3, 0.5, 0.8, 1.1, 1.5, 2.0` |

其中 `goal_distance` 由 `/plan` 剩余路径长度计算，`speed` 由 `/odometry` 实际速度计算，
`obstacle_lateral` 由经静态地图过滤后的实时扫描点计算；训练代理环境使用同一分箱函数。

### 6.2 训练与多随机种子测试

训练种子分别取 `42/43/44`，每种子 12000 episode、每 500 episode 选择最优 checkpoint；
代理评估最优分数分别为 `seed42=-12.1`（best episode 12000，443 个状态）、
`seed43=-13.5`（best episode 10500）、`seed44=-17.1`（best episode 2500）。
最终选取 seed 42 策略 `rl_policy.json`，在完整 ROS/Gazebo 闭环中用 `seed=42/43/44`
各跑 3 个场景；同时用相同三随机种子复测规则候选参数 `d5`：

| 场景 | 规则 d5 三次均值 s（范围） | RL 细化策略三次均值 s（范围） | 规则 d5 动态净空 | RL 动态净空 |
|---|---:|---:|---:|---:|
| open | 6.79（6.52–7.25） | 7.55（7.04–8.10） | — | — |
| corner | 6.53（6.49–6.58） | 7.72（6.93–8.74） | — | — |
| dyn_cross | 17.76（16.99–18.33） | 20.63（20.04–21.38） | 0.361–0.394 | 0.618–0.639 |

结果：

- 规则 d5 与细化 RL 策略在 3 场景 × 3 种子共 18 次闭环中全部 `pass=true`，无碰撞，
  终点误差均 ≤0.135 m，动态最小净空均 ≥0.10 m；
- 细化状态后 RL 策略在完整闭环中变得更保守：动态净空提高到约 0.63 m，但耗时比 d5
  慢约 11–18%；代理环境与完整闭环之间的执行/感知差异仍使 RL 策略未能直接转化为
  更高通行效率；
- 多随机种子下规则 d5 的时间波动约 ±0.4 s，RL 波动约 ±0.5 s（corner ±0.9 s）；
  说明后续 RL 训练需要更充分的场景随机化、状态覆盖和 sim-to-real 校准。

### 6.3 测试与提交

- `pytest tools/navigation_diagnostics/test_speed_limiter.py -q`：10 项通过；
- `wall_lab` 测试：12 项通过。
