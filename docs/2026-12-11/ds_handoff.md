# ds_handoff · 2026-12-10 夜 → 12-11 凌晨

> 工作内容：底盘速度链校准 → 雷达盲区问题 → 云台稳像（小陀螺）方案落地
> 收尾状态：**核心突破已验证，集成标定未完成**

---

## 0. 先看这里：当前系统有一处需要立刻处理的配置

`~/ros_ws_chassis_ds1210` 的 `mppi_chassis.yaml` 里：

```yaml
fake_vel_transform:
  output_cmd_vel_topic: /cmd_vel_raw     # ← 当前是这个
```

`/cmd_vel_raw` 需要 `~/gimbal_spin.py` 继电器转发到 `/cmd_vel` 才能驱动底盘。
**如果 `gimbal_spin.py` 没在跑，导航发的速度到不了底盘**（车不动）。

两种处理（二选一）：

```bash
# A) 恢复标准链路（不做自转实验时用这个）
sed -i '/output_cmd_vel_topic/d' ~/ros_ws_chassis_ds1210/src/pb2025_nav_bringup/config/reality/mppi_chassis.yaml
cp ~/ros_ws_chassis_ds1210/src/pb2025_nav_bringup/config/reality/mppi_chassis.yaml \
   ~/ros_ws_chassis_ds1210/install/pb2025_nav_bringup/share/pb2025_nav_bringup/config/reality/mppi_chassis.yaml

# B) 保留链路，起继电器（enabled=false 时纯透传，不影响正常导航）
source /opt/ros/humble/setup.bash && source ~/ros_ws_chassis_ds1210/install/local_setup.bash
setsid nohup python3 ~/gimbal_spin.py --ros-args -p enabled:=false > /tmp/gimbal_spin.log 2>&1 &
```

---

## 1. 本次做了什么（时间顺序）

| # | 事项 | 结果 |
|---|---|---|
| 1 | 固件 JETSON 限幅 1.0→2.0（遥控保持 1.0） | ✅ 已烧录、已推送 `07e0209` |
| 2 | 横移速度阶梯 0.50→1.00→1.50 实测 | ✅ 1.5 档 2 m 用时 2.0 s、峰值 1.16 m/s |
| 3 | 操作反馈"1.5 太剧烈" → 纵向 1.5/横向 1.0 | ✅ 已推送 `8f43858` |
| 4 | 再调为 **纵向 0.8 / 横向 1.0**（实车手感确认） | ✅ 已推送 `b9a4718` |
| 5 | TF 查询时间超前 30~40 ms 导致里程计丢帧 | ✅ 查询回退 40 ms，告警 0 次、`/odometry` 47 Hz 无断流（`3c00d1e`） |
| 6 | A 方案：底盘 +y 跟踪路径切线（雷达"往前看"） | ❌ 失败并回滚（转向收敛不了、横向偏差 0.04→0.22 m） |
| 7 | C2 方案：上位机按 −wz 发云台相对角做稳像 | ❌ 失败（零点/参考系不符，云台大幅甩动） |
| 8 | 固件+上位机联调：关节遥测回传设定值 | ✅ `df0abd1` + 驱动 `0f8f813` |
| 9 | 定位云台振荡根因（ENCODE 相对角环极限环） | ✅ 降增益只降频率不消幅度，证否调参路线 |
| 10 | **USB 云台指令切 GYRO 绝对角** | ✅ 振荡消失，阶跃单调、稳态误差 -0.6°（`cdc3a3a`） |
| 11 | **C 核心验证**：底盘转 37°、雷达世界朝向变 -0.1° | ✅✅ 云台稳像成立 |
| 12 | 导航+自转集成测试 | ⚠️ 到点 0.20 m、偏差 0.10 m，但转速约 1.6 倍、云台漂 15.8° |
| 13 | 架车（轮子离地）转速标定 | ⚠️ 小指令反馈≈0（疑似低速量化），3.0 指令峰值 3.16 |
| 14 | 地面标定（放地上，量实际转角） | ⏸ 未完成（Jetson 掉线） |

---

## 2. 关键结论（可直接复用）

### 2.1 云台：ENCODE vs GYRO

| 模式 | PID | 表现 |
|---|---|---|
| `GIMBAL_MOTOR_ENCONDE`（相对角） | `YAW_ENCODE_RELATIVE_PID_*`（KP15/KD5） | **恒定设定值下也出现 ±1.5~3.0 rad、1~2 Hz 极限环** |
| `GIMBAL_MOTOR_GYRO`（绝对角，IMU 系） | `YAW_GYRO_ABSOLUTE_PID`（KP4/KD0.5） | 阶跃单调跟随，稳态误差 -0.6°，**无振荡** |

修复（`gimbal_task.c`）：

```c
if (usb_gimbal_active) {
    gimbal_yaw_motor.gimbal_motor_mode   = GIMBAL_MOTOR_GYRO;
    gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
}
...
// 绝对角设定值，带 3 rad/s 限速（USB_GIMBAL_MAX_RATE）
gimbal_yaw_motor.absolute_angle_set = usb_gimbal_yaw_set;
```

**⚠️ 语义变更**：`cmd_gimbal_joint.yaw` 现在是**绝对角（IMU 系）**，不再是相对角。
自瞄/上层任何使用该接口的代码都要同步改。

### 2.2 云台稳像（小陀螺的技术前提）

```
底盘 wz=0.5 rad/s × 2.5 s（转过 37°）
→ 云台 IMU 仅变 1.0°
→ 雷达 map→front_mid360 世界朝向仅变 -0.1°
```

原理：云台保持绝对角 → 雷达坐标世界稳定；车体在雷达下方旋转 → 车体对雷达的遮挡扫过全向。

### 2.3 里程计与稳像的关系（容易踩坑）

- 云台稳像后，**`/odometry`（LIO/雷达系）不再等于车体旋转**
- 导航必须用 `/odometry_fake`（底盘系，经关节 TF 换算）——现有架构已经是对的
- 固件侧：`chassis_yaw = rad_format(INS_yaw − 云台相对角)`（`chassis_task.c:567`），已经处理稳像

### 2.4 报文联调（重要基建）

0x0C 关节包 **18 → 26 字节**，新增 `pitch_set` / `yaw_set`（固件内部 `relative_angle_set`）。
驱动新增 `gimbal_pitch_set_joint` / `gimbal_yaw_set_joint`。

**固件与驱动必须成对升级**，否则关节包解析错位。

### 2.5 云台指令的在线条件

驱动侧 `cmd_gimbal_joint` **300 ms** 无新消息 → 固件 `usb_gimbal_active=0` → 回落到遥控行为（云台会跟随车体）。
所以任何"保持云台"的节点必须 **≥10 Hz 持续发布**。

### 2.6 底盘转速与指令不符

```c
// chassis_task.h:71
#define MOTOR_DISTANCE_TO_CENTER 0.223f
wheel_speed[i] = ±vx ± vy − 0.223f * wz_set;
```

地面实测：0.4 rad/s 指令 → 实际约 1.6 倍；架车测试大指令（3.0）峰值 3.16。
**小指令反馈显示 0**，怀疑 M3505 转速反馈在低速段量化粗糙，需要物理量角当真值。

---

## 3. 提交清单

| 仓库 | 提交 | 内容 | 注意 |
|---|---|---|---|
| `sentry_ctrl` | `07e0209` | JETSON 限幅 2.0 | 已推送 |
| `sentry_ctrl` | `d803bcc` | .gitignore *.log | 已推送 |
| `sentry_ctrl` | `df0abd1` | 关节遥测加设定值 | 已推送 |
| `sentry_ctrl` | `cdc3a3a` | **USB 云台切 GYRO** | 已推送 |
| `standard_robot_pp_ros2_kaiwu` | `0f8f813` | 驱动解析设定值 | 已推送 |
| `pb2025_sentry_nav_kaiwu` | `b9a4718` | 纵向0.8/横向1.0 | 已推送 |
| `pb2025_sentry_nav_kaiwu` | `3c00d1e` | 横移1.5 + TF回退40ms | 已推送 |
| `pb2025_sentry_nav_kaiwu` | `e23b457` | A 方案文档 | 已推送 |
| `pb2025_sentry_nav_kaiwu` | `ac2c019` | GYRO 稳像文档 | 已推送 |

> ⚠️ Jetson 本地 `standard_robot_pp_ros2_kaiwu` 的历史与远端**分叉**（本地 `88bbf3b`，远端 `0f8f813`，内容相同）。
> 建议在 Jetson 上 `git fetch origin && git reset --hard origin/main`（先确认没有未提交改动）。

---

## 4. 现场状态

- 机器人：用户已"架起来"（轮子离地、不保证水平），后按指示放回地面（掉线时状态未确认）
- 导航栈：运行中
- `gimbal_spin.py`：已停止（所以 `/cmd_vel` 链路当前是断的，见第 0 节）
- 云台：无指令 → 回落遥控行为，静止
- 车体：最后一次确认 `|v|=0, |wz|=0`

---

## 5. 下一步（按优先级）

### P0：恢复速度链路
见第 0 节，二选一。

### P1：地面转速物理标定（15 分钟）

```
① 地面贴基准线，车头对准
② 发 wz=0.4 持续 2.0 s（理论 45.8°）
③ 用量角器/手机指南针量实际转角 θ，重复 3 次
④ 比例 k = θ / 45.8°
```

- `k ≈ 1.6` → 改 `MOTOR_DISTANCE_TO_CENTER`（0.223 × 1.6 ≈ 0.357）
- 或在上层乘 `1/k`（零风险，推荐先这么办）

### P2：导航 + 自转 + 云台保持 复测

- 用修正后的 spin_rate
- 记录：到点误差、横向偏差、`/odometry` 断流次数、**雷达世界朝向变化**
- 目标：雷达世界朝向变化 < 5°、到点误差 < 0.25 m

### P3：覆盖率量化
静止旋转 2~3 圈，按方位角统计 `/registered_scan` 点数，出覆盖极坐标图，验证"遮挡扫过全向"是否真的成立。

### P4（可选）：固件小陀螺
若上层方案稳定，可考虑把"自转 + 稳像"下沉到固件（USB 触发 + 转速可配，用户说 5 rad/s 可以）。
现有 `chassis_auto_spin_control()` 只设 `wz`（写死 9.5 rad/s），**不碰云台**，需要另外加稳像逻辑。

---

## 6. 复现命令速查

```bash
# 启动导航（chassis profile）
bash ~/start_nav.sh

# 云台保持在当前绝对角（保持 USB 云台在线，20 Hz）
ros2 topic pub --rate 20 /cmd_gimbal_joint sensor_msgs/msg/JointState \
  "{name: ['gimbal_pitch_joint','gimbal_yaw_joint'], position: [0.48, 1.17]}"

# 底盘自转（需 gimbal_spin 继电器在跑）
ros2 param set /gimbal_spin enabled true
ros2 param set /gimbal_spin spin_rate 0.4

# 看云台设定值/反馈值
ros2 topic echo /serial/gimbal_joint_state --once
```

---

## 7. 踩过的坑（避免重复）

1. `cmd_gimbal_joint` 300 ms 超时会切模式 → 必须持续发
2. 关节包 18→26 字节，固件/驱动必须成对升级
3. `gimbal_yaw_joint`（IMU 角）与 `gimbal_yaw_odom_joint`（编码器相对角）**不是同一个量**
4. 云台 ENCODE 相对角环本身不稳（KP15/MAX_OUT15），不要在这条路上继续调参
5. 云台稳像后 `/odometry` 不代表车体，导航要用 `/odometry_fake`
6. TF 查询要回退 40 ms，否则动态底盘 TF 比里程计晚几十毫秒会整周期丢帧
7. 架车测低速转速不可信（电机转速反馈低速量化）
