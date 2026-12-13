# Windows 端接手核查与下一步计划 · 2026-12-13

接续 [轮速积分与直行偏航复核](README.md)。本轮在 Windows 端完成仓库同步、下位机
`fix/chassis-motion-telemetry`（`0182cf5`）的**编译链核查**与**偏航/轮心距逻辑复核**，
并给出可执行的分阶段实验计划。**未上电、未烧录、未下发运动指令。**

## 1. 仓库同步状态

| 仓库 | 分支 | 提交 | 状态 |
|---|---|---|---|
| 上位机 | `waypoint_test` | `8763923` | 本地已快进对齐，工作区干净 |
| 下位机 | `fix/chassis-motion-telemetry` | `0182cf5` | 已切到该分支（`faa2f77` + √2 遥测修正） |

工作区保护：下位机仅 2 个 Keil 工程文件存在**换行差异**（`RTE_Components.h`、`uvprojx`，
`git diff` 为空），另有 2 个未跟踪的链路测试脚本，均未改动。构建备份已移到
`E:\RM\_fw_backup_20261213\`（仓库外）。

## 2. 下位机构建链核查（Windows 端确实能做整机链接）

### 2.1 Keil CLI（UV4 -b）不可用

```
UV4.exe -b xxx.uvprojx -j0 -o log   → exit=15，不生成日志
```
试过 4 种参数组合、清空残留进程、绝对/相对日志路径，均失败。工程本身是好的
（12-11 21:38 在 GUI 里全量构建成功，License: MDK-ARM Plus，ARMCC 5.06 update 5）。

**结论：UV4 批处理模式在本机不可用，改用 ARMCC + armlink 直接复现 Keil 的编译/链接。**

### 2.2 ARMCC 单文件编译（0182cf5）

用工程自身的 include 路径与宏（从 `uvprojx` 提取）：

```
armcc --c99 -c -O2 --cpu Cortex-M4.fp --apcs=interwork -DUSE_HAL_DRIVER -DSTM32F407xx ... \
      -o standard_tpye_c\robot_comm.o ..\application\robot_comm.c
→ exit=0，0 warning
```

### 2.3 armlink 整机链接（增量，等价 Keil 的 Build）

Keil 生成的 `standard_tpye_c.lnp` 含全部 118 个对象与链接参数，用
`armlink --via standard_tpye_c\standard_tpye_c.lnp` 复现整机链接：

```
Program Size: Code=78272 RO-data=7108 RW-data=1292 ZI-data=58940
→ 0 error 0 warning
```

对照 12-11 的 `faa2f77` 构建（Code=78240）：**+32 字节**，与 `send_motion()` 新增的
两次浮点乘一致。hex：241178 → 241289 字节，起始地址 `0x08000000`，复位向量 `0x080003DD`
（Thumb 位正确）。

> 产物：`MDK-ARM\standard_tpye_c\standard_tpye_c.{axf,hex}`（12-13 15:34 生成）
> 回退备份：`E:\RM\_fw_backup_20261213\standard_tpye_c.hex.bak_before_sqrt2`

### 2.4 主机测试

`python3 -m unittest tests.test_motion_telemetry` 在 Windows 上因默认 GBK 解码
`robot_comm.c`（含 UTF-8 中文注释）而失败；设 `PYTHONUTF8=1` 后 **PASS**。
建议后续给该测试加 `encoding='utf-8'`（跨平台）。

### 2.5 烧录通道

`openocd -f interface/cmsis-dap.cfg` → **unable to find a matching CMSIS-DAP device**。
当前 DAP-Link 未连接（12-11 曾可用，VID:PID=0x303a:0x4026）。烧录需现场插上调试器。

## 3. 偏航 / 轮心距逻辑复核

### 3.1 当前实现（`chassis_task.c`）

```c
// 指令（第 769-772 行）
wheel_speed[0] = -vx - vy - D*wz;   // D = MOTOR_DISTANCE_TO_CENTER = 0.45
wheel_speed[1] = +vx - vy - D*wz;
wheel_speed[2] = +vx + vy - D*wz;
wheel_speed[3] = -vx + vy - D*wz;

// 反馈（第 561-563 行）
vx = (-s0 + s1 + s2 - s3) * 0.25;      // MOTOR_SPEED_TO_CHASSIS_SPEED_VX
vy = (-s0 - s1 + s2 + s3) * 0.25;
wz = (-s0 - s1 - s2 - s3) * 0.25 / 0.45;
```

`s = CHASSIS_MOTOR_RPM_TO_VECTOR_SEN(0.0004158) × speed_rpm`，即轮面线速度（按 76 mm
轮径、19.2 减速比反算）。**指令与反馈在代数上互为逆运算**（已逐项代入验证：vx、vy、wz
三项都能还原），所以反馈公式本身没有符号错误。

### 3.2 三组历史测量互相矛盾

| 来源 | 测量量 | 结论 | 隐含常数 |
|---|---|---|---|
| 12-10 `retest_vy050` | 纯旋转：指令积分 vs 底盘 TF | 比值≈1.0 | D≈0.223 |
| 12-11 `b598cd9` | 纯旋转：指令 vs 实测 | 仅 0.35~0.51 | 改 D=0.45 后≈1.0 |
| 12-13 G / 本轮 | 直行：轮速积分 vs TF/点云 | 平移比 1.437（≈√2）；偏航比 2.4~2.8 | D 需 0.16~0.23 |

三者不能同时成立。已知可行的分解：

1. **平移路径存在 √2 误差**（`0182cf5` 已在遥测侧修正）。四轮沿 45° 滚动时，均值是
   本体速度的 1/√2；指令侧同样少了 1/√2，因此**机器人实际平移速度是指令的 √2 倍**，
   而反馈只报 1/√2。这与点云/轮速位移比 1.437 完全吻合。
2. **旋转路径不受该 √2 影响**（四轮同向等量偏置，不做投影），因此 `D=0.45` 对旋转是
   自洽的——`b598cd9` 的复测也支持这一点。
3. 但**直行偏航**上，轮速积分仍只有 TF/点云的 1/2.4~1/2.8，且不能由单一比例解释
   （G 组 2.77、本轮 2.44），所以还存在**与轮速无关的偏航来源**：轮径差异、接地滑移、
   车架柔性，或**TF 推理本身的艺术性误差**（底盘 yaw = 雷达 yaw − 关节角，关节在运动中
   有约 1.19° 波动，且 40 ms 回退会放大瞬时差）。

### 3.3 关键缺口

- 遥测只有**合成速度**，无法区分四个轮子；
- 没有**独立的底盘角度参考**：IMU 在云台上，`chassis_yaw = INS_yaw − 关节角` 与 TF 同源；
- `b598cd9` 遗留记录"反馈 wz 符号与指令相反（+1.0 指令反馈 -0.40）"**未闭环**，
  在符号未确认前，任何旋转比例标定都不可信。

## 4. 下一步可执行计划

### 阶段 A：不改固件，先建立可信的底盘角度参考（最优先）

**核心思路**：云台 GYRO 模式能稳定保持绝对角，则底盘转动时**关节角的变化量等于底盘
转角**（反号），关节编码器是 14 位绝对编码器（0.022°/LSB），精度远高于轮速积分。

| 步骤 | 动作 | 判据 |
|---|---|---|
| A1 | 静态：发固定 `/cmd_gimbal_joint`（20 Hz，保持当前绝对角），静置 30 s | 关节波动 < 0.2°；确认保持有效 |
| A2 | 纯旋转 +0.3 rad/s × 2 s（不发平移）| 关节变化 ≈ −0.6 rad；记录轮速积分与点云 |
| A3 | 纯旋转 −0.3 rad/s × 2 s | 与 A2 **符号相反、幅值相近** |
| A4 | 直行 0.3 m/s × 1.5 s（角速度指令 0）| 关节变化 → 底盘偏航真值 |

**停止条件**：关节角变化与指令方向不一致、或幅值差 > 30%、或任何时刻底盘位置步长
> 30 mm、或反馈丢失 → 立即停，不进入下一阶段。

**产出**：一张表（指令 / 关节推算 / 轮速积分 / 点云）× 两种方向 × 两种运动。
用它可以一次性判定：
- 旋转符号是否正确（A2/A3 反号即对）；
- 旋转比例常数（A2/A3 的 关节推算 ÷ 指令）；
- 直行偏航是否真实存在、量级多少（A4）。

### 阶段 B：分轮可见性（需要固件改动）

若 A4 证明偏航真实存在，则必须看到四轮。两个方案：

| 方案 | 改动 | 风险 |
|---|---|---|
| B1 打开 `ROBOT_COMM_TEXT_TELEMETRY`，按行输出 `W,s0,s1,s2,s3,vx_fb,vy_fb,wz_fb` | 固件 10~20 行 + 上位机解析脚本 | 文本带宽低（10 Hz），不影响二进制协议 |
| B2 新增二进制包 `0x0E`（4×int16 rpm + 4×int16 设定 + 4×int16 电流） | 固件 ~40 行 + 驱动解码 | 需同步改驱动，协议版本要对齐 |

建议先 B1（可逆、不动现有协议），验证后再决定是否固化为 B2。

### 阶段 C：修正与回归

按 A/B 的结论再决定是否修改 `MOTOR_DISTANCE_TO_CENTER`、轮径/减速比、或四轮标定。
**在 A 阶段结论出来之前，不动 `0.45`。**

## 5. 烧录方案与回退（待现场确认后执行）

| 项 | 内容 |
|---|---|
| 目标 | `standard_tpye_c.hex`（12-13 15:34，`0182cf5`，Code=78272） |
| 校验 | 起始 `0x08000000`、复位向量 `0x080003DD`；SHA256 随烧录记录留存 |
| 命令 | `openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg -c "program ... verify reset exit"` |
| 前置 | DAP-Link 插入并枚举；底盘**断电或急停按下**；遥控器开机值守；场地为"拐角形"围挡 |
| 回退 | 重烧 `E:\RM\_fw_backup_20261213\standard_tpye_c.hex.bak_before_sqrt2`（`faa2f77`） |
| 烧后首检 | 只上电不使能：确认串口 0x0C/0x08 帧率与长度正常、CRC 错误计数为 0 |

## 6. 需要现场确认的三件事

1. **DAP-Link 现在能否插上**（当前枚举不到）；
2. **底盘能否架起**（阶段 A 也可先在架空状态做"轮子空转"对照，风险更低）；
3. `b598cd9` 记录的"反馈 wz 符号相反"当时是怎么测的——若用 IMU（云台）测的，符号结论
   可能不成立，A2/A3 可以直接证伪。

## 7. 附加发现（未验证，先记录）

复核固件 `chassis_task.c` 的 `CHASSIS_VECTOR_NO_FOLLOW_YAW`（JETSON 导航模式）时发现：

```c
fp32 relative_yaw = rad_format(gimbal_absolute_yaw - chassis_absolute_yaw);
vx_set =  cos(relative_yaw) * vx_set + sin(relative_yaw) * vy_set;
vy_set = -sin(relative_yaw) * vx_set + cos(relative_yaw) * vy_set;
```

即**固件认为上位机下发的是云台坐标系速度**，会再用云台相对角转一次到车体系。
而上位机 `fake_vel_transform` 在下发前已经用 `chassis_joint_yaw_` 转过一次
（`transformVelocity()`，`spin_while_moving_` 分支）。

两者是否正好互为逆运算，取决于导航侧的 `robot_base_frame` 与
`fake_vel_transform` 的 `robot_base_frame` 参数组合。12-11 把 costmap 的
`robot_base_frame` 从 `gimbal_yaw_fake` 改成 `base_footprint`，**可能改变了这一链的一致性**。

建议在阶段 A 之前先做一次**静态核对**（不下发运动）：
1. 手动转动云台（或发一个固定云台目标），让 `relative_yaw` 变化约 30°；
2. 发一条**极小**的 vx（如 0.02 m/s，0.5 s），观察底盘实际运动方向是否随云台转动；
3. 若运动方向随云台角旋转，说明固件确实按云台系解释，上位机必须下发云台系速度。

该项与轮速标定解耦，可并行做，但**必须先确认**，否则 C 方案的"自转 + 平移"会被
这条链路放大成方向漂移。
