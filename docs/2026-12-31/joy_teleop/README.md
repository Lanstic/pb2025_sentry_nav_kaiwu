# 手柄手动遥控（PXN P5 无线接收器）· 2026-12-31

## 方案（B：手动直控）

P5 以 **PC 接收器 + Xinput 档位**（通道灯 2 常亮）连到 Jetson；Linux `xpad`
驱动枚举为 `Xbox 360 Controller`，`/dev/input/js0`。ROS `joy` 包的 `joy_node`
发布 `/joy`；新增 `tools/joy_teleop.py` 把它翻译成三条手动通道，再由
`tools/cmd_vel_manual_mux.py` 在继电器前与导航速度做优先级选择。

```text
joy_node ──/joy──► joy_teleop ──/cmd_vel_manual (linear.z=1 接管 / 0 释放)──┐
                                                                          ▼
导航：controller → speed_limiter → fake_vel_transform ──/cmd_vel_raw──► cmd_vel_manual_mux
                                                                          │
                                                                          ▼
                                                           /cmd_vel_relay_input → nav_relay(chassis_drive)
                                                                          → /cmd_vel → standard_robot_pp_ros2 → 固件
云台：joy_teleop ──/cmd_gimbal_joint──► 驱动 cmdGimbalJointCallback → 固件 gimbal_task（绝对角）
小陀螺：joy_teleop ──/spin_mode_request──► nav_spin_request（覆写默认 mode）→ /cmd_mode_request → 固件 tracking
```

速度帧：手动 Twist 的 `linear.x/y` 与导航 `/cmd_vel_raw` 一样是**云台坐标系**
（x 沿云台 yaw 朝向，y 向左）。固件 `CHASSIS_VECTOR_NO_FOLLOW_YAW` 用云台相对角
把它转到车体系，所以左摇杆推前 = 沿云台当前朝向走；小陀螺时云台保持世界角，
车体在下方旋转，平移方向不变。**不发布 `/cmd_shoot`。**

## 按键表（Xbox/xpad 编号）

| 输入 | 编号 | 功能 |
|---|---:|---|
| **LB**（按住） | 按键 4 | 手动接管使能；松开立即归零并退出接管 |
| RB（按住） | 按键 5 | 高速档（平移 0.8→1.6 m/s，自转 1.0→1.5 rad/s） |
| 左摇杆上下 / 左右 | 轴 1 / 0 | 底盘平移（推前=+vx，左推=+vy），死区 0.08 后线性重映射 |
| 十字键左右 | 轴 6 | 底盘自转 wz（右=顺时针=负）；小陀螺开着时忽略（置 0） |
| 右摇杆左右 | 轴 3 | 云台 yaw（右推世界 yaw 减小），±1.0 rad/s |
| 右摇杆上下 | 轴 4 | 云台 pitch（上推增大），±0.6 rad/s |
| **X**（按住） | 按键 2 | 云台 pitch 上抬键位 +0.5 rad/s |
| **B**（按住） | 按键 1 | 云台 pitch 下压键位 -0.5 rad/s |
| **A**（点按） | 按键 0 | 切换小陀螺 3 rad/s（`tracking==2`）开/关 |
| **Y**（点按） | 按键 3 | 切换小陀螺 8 rad/s（`tracking==4`）开/关 |
| 不发射 | — | 无 `/cmd_shoot` 输出 |

云台输出为 **IMU 世界系绝对角**（`gimbal_pitch_joint` / `gimbal_yaw_joint`），
与固件 `main`（`1ceb3a0`）的 USB 云台语义一致；上电/接管时以当前反馈为起点，
yaw 连续回绕，pitch 软限位为接管时刻 ±0.15 rad（参数 `pitch_limit`）。

## 安全语义

* LB 松开 → 立即发归零 Twist（`linear.z=0`）+ 小陀螺请求 0；mux 复位并向继电器发一帧零速，
  导航 `/cmd_vel_raw` 恢复转发。**若当时有活动导航目标，车会回到自主控制。**
* 手柄断联（0.25 s 无 `/joy`）→ 进入 FAILSAFE：保持接管锁存并持续发零速（mux 也持续
  输出零），不会自动交还导航；手柄恢复后需 LB 已松开才退出，或按住 LB 重新接管。
* 云台反馈丢失（0.35 s）→ 零速且不更新云台，保持接管锁存；反馈恢复时目标重新对齐反馈。
* 手动节点进程死亡 → mux 在 `manual_timeout=0.25 s` 后持续输出零速（fail-safe，不回落导航）。
* 启动时若 `/dev/input/js0` 存在，`SENTRY_NAV_JOY_TELEOP=auto` 会自动启动
  `joy_node + joy_teleop`；`=0` 可关闭（mux 仍作为透明透传运行）。

## 启动参数

```bash
# 默认：自动检测 js0（有手柄即启用）。默认小陀螺请求仍是 3 rad/s（nav 原行为）
bash ~/start_nav.sh map /path/to/map      # 或 bash ~/start_nav.sh

# 纯手动调试：关掉导航默认的 3 rad/s 小陀螺；松开 LB 后完全静止
SENTRY_NAV_SPIN_MODE=0 bash ~/start_nav.sh map /path/to/map

# 关掉手柄（退回原行为）
SENTRY_NAV_JOY_TELEOP=0 bash ~/start_nav.sh map /path/to/map
```

## 离线验证（2026-12-31，隔离 ROS_DOMAIN_ID=205，合成 /joy，不接车体）

| 输入 | 期望 | 实测 |
|---|---|---|
| IDLE | 无手动接管 / 无云台输出 / 无小陀螺覆写 | ✓ |
| LB + 左摇杆上推 0.5 | 手动 `vx≈0.365`、`linear.z=1`、spin=0 | ✓ 0.365 |
| LB + 右摇杆右 0.5 | 云台 yaw 减小 | ✓ 0.20→-0.13 |
| LB + 右摇杆上 0.5 | 云台 pitch 增大并受 ±0.15 限位 | ✓ 0.40→0.55 顶限 |
| LB + A / Y | spin 2 / 4 | ✓ 2 / 4 |
| LB + B（pitch 下压键） | 目标减小 | ✓ 0.55→0.35 |
| LB + RB + 左摇杆上推 0.5 | vx 翻倍 | ✓ 0.730 |
| 松开 LB | 手动归零、`linear.z=0`、spin=0 | ✓ |
| mux：仅导航 | 转发 `/cmd_vel_raw` | ✓ 0.3 透传 |
| mux：手动接管中同时有导航 | 输出为手动值 | ✓ 0.365 |
| mux：手柄断联 | 输出零速 | ✓ |
| 松开后 | 立即归零并恢复导航转发 | ✓ 0.3 透传 |

## 待实车确认

1. 实际手柄按钮/轴编号与符号（按 Xbox 标准布局写的，P5 在 xpad 下应为同一套）。
2. 云台 pitch 正方向（X/右摇杆上是否真的抬头）；如果反了，交换 `button_pitch_up/down` 或反向参数。
3. 小陀螺 3/8 rad/s 切换在固件主分支（`1ceb3a0`）上的实际手感与切换时序。
4. 手动平移/自转方向与速度（继电器仍按 `linear_command_scale=0.70` 缩放）。

## 部署与回退

* 新文件已加入 `pb2025_nav_bringup` 之外的 `tools/` 并纳入 `nav_preflight.py` 检查列表。
* 已部署到 Jetson 发布目录 `~/ros_ws/nav_releases/0257199-kkRjzgPn/src/tools/`：
  `joy_teleop.py`、`cmd_vel_manual_mux.py`、更新 `start_nav.sh` 与
  `navigation_diagnostics/nav_preflight.py`。
* 部署前备份：`~/ros_ws/nav_releases/backup_joy_teleop_20261231-225002/`（旧
  `start_nav.sh`、`chassis_drive.py`、`nav_preflight.py`）。
* `chassis_drive.py`（已部署版本）未修改；mux 通过 `input_cmd_topic:=/cmd_vel_relay_input`
  接入继电器，因此继电器自身的限幅/缩放/模式逻辑保持原样。
