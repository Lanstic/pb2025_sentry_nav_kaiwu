# sentry_decision

独立的 BehaviorTree.CPP 4.x 哨兵决策节点，用于：

- 读取 `region.yaml` 与 `sim_test.csv`
- 通过 `NavigateToPose` action 下发导航目标（不直接发布 `/cmd_vel`）
- 订阅 `/referee_state` 模拟/接入裁判系统状态
- 订阅 `/goal_blocked`，目标被占据时保持等待且不触发超时
- 通过 `BT::Groot2Publisher` 在端口 5555 提供 Groot2 实时监控

## 目录

- `behavior_trees/sentry_decision.xml`：BT.CPP v4 行为树
- `behavior_trees/sentry_decision.btproj`：Groot2 工程文件
- `behavior_trees/` 与 `config/decision.yaml`：默认路径配置
- `src/`：决策节点、区域解析、航点解析、自定义 BT 节点
- `test/mock_nav2_sim.py`：决策层模拟导航（真实地图 A* 路径 + TF + NavigateToPose action）
- `test/sim_decision_closed_loop.py`：自动化闭环测试 / 手动仿真入口

## 构建

Humble 官方 apt 只有 BehaviorTree.CPP 3.8，本包使用单独编译的 BehaviorTree.CPP 4.5.1：

```bash
# 1) 编译本机已有的 BT.CPP 4 源码到独立前缀（示例路径）
cmake -S /home/whiper/SCURM_SentryNavigation_go2/BehaviorTree.CPP \
      -B /tmp/btcpp4_build \
      -DCMAKE_INSTALL_PREFIX=/tmp/btcpp4_install \
      -DCMAKE_BUILD_TYPE=Release \
      -DBTCPP_SHARED_LIBS=ON -DBTCPP_BUILD_TOOLS=OFF \
      -DBTCPP_EXAMPLES=OFF -DBTCPP_UNIT_TESTS=OFF \
      -DBTCPP_GROOT_INTERFACE=ON -DBTCPP_SQLITE_LOGGING=OFF
cmake --build /tmp/btcpp4_build -j2
cmake --install /tmp/btcpp4_build

# 2) 编译 ROS 包
source /opt/ros/humble/setup.bash
export CMAKE_PREFIX_PATH="/tmp/btcpp4_install:${CMAKE_PREFIX_PATH:-}"
colcon build --base-paths sentry_decision_msgs sentry_decision \
  --packages-select sentry_decision_msgs sentry_decision \
  --build-base /tmp/sentry_ws/build \
  --install-base /tmp/sentry_ws/install
```

## 自动闭环测试

```bash
source /opt/ros/humble/setup.bash
source /tmp/sentry_ws/install/local_setup.bash
python3 sentry_decision/test/sim_decision_closed_loop.py \
  --domain-id 197 --out /tmp/sentry_sim_run
```

覆盖：正常巡逻 → 低血量回 `home_site` 并等待恢复 → 区域失守去
`gain_region` → 防守去 `defend_region` → `/goal_blocked` 等待与恢复 →
裁判消息超时 `WAIT_REFEREE` 与恢复。测试不启动真实导航、串口或任何实车设备。

## 手动发布裁判系统状态仿真

```bash
source /opt/ros/humble/setup.bash
source /tmp/sentry_ws/install/local_setup.bash
python3 sentry_decision/test/sim_decision_closed_loop.py \
  --manual --domain-id 196 --out /tmp/sentry_decision_manual
```

脚本会启动 mock 导航 + `sentry_decision_node`，保持运行并打印命令。

### 打开 Groot2

- 运行：`/home/whiper/Groot2/groot2.sh`
- Editor 打开：`sentry_decision/behavior_trees/sentry_decision.btproj`
- Monitor 连接：`127.0.0.1:5555`（publisher 端口 5556）

### 手动发布状态

另开终端：

```bash
source /opt/ros/humble/setup.bash
source /tmp/sentry_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=196 RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# 正常巡逻（血量 400、我方占中心）
ros2 topic pub -r 2 /referee_state sentry_decision_msgs/msg/RefereeState \
  "{hp: 400.0, zone_status: true, is_defence: false, is_attack: false}"

# 低血量回防（改 hp 为 120）
ros2 topic pub -r 2 /referee_state sentry_decision_msgs/msg/RefereeState \
  "{hp: 120.0, zone_status: true, is_defence: false, is_attack: false}"

# 中心失守 -> 去 gain_region
ros2 topic pub -r 2 /referee_state sentry_decision_msgs/msg/RefereeState \
  "{hp: 400.0, zone_status: false, is_defence: false, is_attack: false}"

# 防守 -> 去 defend_region
ros2 topic pub -r 2 /referee_state sentry_decision_msgs/msg/RefereeState \
  "{hp: 400.0, zone_status: true, is_defence: true, is_attack: false}"

# 手动阻塞 / 解除
ros2 topic pub --once /goal_blocked std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /goal_blocked std_msgs/msg/Bool "{data: false}"

# 观察决策输出
ros2 topic echo /decision/state
ros2 topic echo /decision/current_region
ros2 topic echo /decision/goal_blocked
```

`/referee_state` 需要持续发布（建议 `-r 2`）；超过行为树中的
`RefereeGuard.timeout_s`（默认 3 s）未更新会进入 `WAIT_REFEREE` 并取消当前导航目标。

## 行为树优先级

```text
RefereeGuard(3s)        -> WAIT_REFEREE（取消导航，直到裁判消息恢复）
HpBelow(210)            -> RETREAT_HOME -> home_site，GoToRegion 保持到 hp >= 350
ZoneMissing             -> CONTEST_GAIN -> gain_region，保持到 zone_status=true
DefenceActive           -> DEFEND_REGION -> defend_region，保持到 is_defence=false
PatrolLoop              -> 按 sim_test.csv 循环 (wait_sec 可由 CSV 第 10 列或参数设置)
```

当前 `region.yaml` 语义：`home_site` 回防补给（航点 0/1），`gain_region` 中心增益区
（航点 2），`defend_region` 防守区（航点 3）。

行为树共 18 个节点实例（含 Groot2 Root 为 19 个），适配 Groot2 免费版 20 节点以下的实时监控限制。

## 增益区 8 rad/s 小陀螺联动

到达 `gain_region` 内的导航目标后，决策节点通过 `/spin_mode_request` 请求固件
`tracking=4`（目标 8 rad/s）；`tools/nav_spin_request.py` 将该请求转发为
`/cmd_mode_request`，并在 1 s 无刷新时自动回落到默认 3 rad/s。

收到下一个导航目标时，决策节点先请求 `tracking=2`（3 rad/s），等待
`/chassis_observation` 的底盘 yaw rate（失败时用 `/serial/robot_motion.wz`）
降到阈值以下并持续一小段时间，然后才发送 `NavigateToPose` 目标。当前参数：

```yaml
spin_region: "gain_region"
spin_region_wait_sec: 5.0       # 增益区航点等待 5 s（覆盖 CSV 等待）
spin_normal_mode: 2             # 3 rad/s
spin_high_mode: 4               # 8 rad/s
spin_down_threshold_rad_s: 3.4  # 减速判定阈值
spin_down_hold_s: 0.25          # 连续低于阈值的时间
spin_feedback_timeout_s: 0.6
```

固件对应 `sentry_ctrl` 提交 `95856e4`（tracking 2/4、3↔8 平滑斜坡、云台锁角）。

阈值、超时、等待时间等端口均可在 Groot2 Editor 中修改 XML 后重新运行。
