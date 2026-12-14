# Gazebo 自转导航对照记录 · 2026-12-15

上位机隔离检出 `verify/pointlio-static-1212` 基于 `0257199`。下位机先检查工作区，再将干净的 `main` 从 `cdc3a3a` 快进至 `a3d2475`，核对了远端。未合并另外的 `fix/chassis-motion-telemetry` 分支。未连接实车或部署。原工作区 15 项暂存内容的二进制补丁 SHA-256 保持为 `a2712d21ea94662a9178d0bf5fb6a018a30533e3713e3b5078e79184b412a92a`。

## 代码核对

- 下位机 `application/chassis_task.h:45` 和 `application/chassis_behaviour.c:277–357,447–454`。普通底盘选择通道为 rc.s[0]，源码注释标为左拨杆。中位为自动旋转，上位为跟随，下位为不移动。两拨杆均在下位时走键盘分支，Ctrl+Z 上升沿选择底盘自转，无新切换时保持原模式。Jetson 走单独的优先分支，不能根据拨杆位置推断导航已叠加自转。
- `application/chassis_behaviour.c:768–889,923–944`。遥控自转按 1.2 秒三次曲线升至 5 rad/s，随后按平移模长衰减，0.30 m/s 对应约 4.976 rad/s。Jetson 分支取收到的三个速度分量。没有自动叠加遥控自转曲线。
- `application/chassis_task.c:705–733`。令 q 为云台世界 yaw 减底盘世界 yaw，平移为 R(+q) 乘输入，角速度取标量。平移参考轴、导航转弯方向和底盘自转方向是不同的量。底盘正向自转时，路径可以左转或右转。
- 上位机 `fake_vel_transform/src/fake_vel_transform.cpp:248–278,292–315,372–398`。chassis 分支以关节角移除相对 yaw，再把底盘系向量经 R(-q) 转回云台参考系。若两端角度同源同时，R(+q) 与 R(-q) 相抵。若下游更新关节角时刻不同，不能把两步简单消去。`pb2025_nav_bringup/config/reality/mppi_chassis.yaml` 中 MPPI 的 wz_max 和 init_spin_speed 都是零。`tools/chassis_drive.py:69,268–283` 默认总角速度限幅为 1.5 rad/s。5 rad/s 属于本次仿真独立注入，未修改实车限幅。

## 测试边界与结论

采用 Gazebo Fortress Server、DART 平面等效驱动、半径 0.40 m 的圆柱体和中心 yaw 关节。模型雷达偏移 (0, 0.15, 0.42) m。使用真实 Nav2 MPPI 优化器与 chassis 内层参数，20 Hz、300 个样本、25 步，仿真步长 5 ms。路径和矩形障碍由 wall_lab 生成。使用延迟 40 ms 的仿真真值作为上游位姿和速度，关节驱动在仿真中使用即时状态。云台 +Y 跟踪局部路径切向。0.5 s 开始自转，2.4 s 后平移。所有组均限合速度 0.30 m/s、指令变化率 0.8 m/s²，最后 0.23 m 用同一比例收尾。平移到点后仍自转。

这里没有运行遥控接收器、固件、串口、完整 Nav2 行为树、生产到点控制器、Point-LIO 或实机 TF。延迟为假设。曲线组代入的是仿真平移模长。不能据此判断实物拨杆标签、传感器盲区、轮胎打滑或实车延迟。播放画面由 CSV 轨迹绘制。

### 单变量结果

逐组数字见 [spin_metrics.csv](spin_metrics.csv)。每个场景分别为 parallel 沿墙、inner 内角左转、outer 外角右转。

1. 先关闭自转 off，再用固定转速 base。保持同一底盘系指令 50 ms 时，内角实际速度相对指令方向误差 P95 从 5.11° 增至 22.81°。去掉 40 ms 延迟的 raw0_inner 仍为 10.62°。由于底盘在保持期间继续转动，施加方向相位偏差从约 6.45° 增至 17.91°，与 5 × (0.04 + 0.0225) rad 吻合。
2. fix 只加保持周期中点外推，相位误差降到约 0.72°。sync 只把中点改成实际离散采样 0–45 ms 的均值 22.5 ms，相位误差降到 0.005° 内，但速度方向误差反升至约 6°。相位误差与运动平顺程度要分别考核。
3. smooth 只把速度更新系数从 1 改为 0.30，再对变化量限幅。三场景各三次，方向误差 P95 最大 4.31° 以内。curve 只改为随平移衰减的自转曲线。
4. 独立分支从 base 切换到 live。保持云台系向量，每个 5 ms 物理步用最新关节角换算。无需额外外推，方向误差 P95 为 5.12–5.13°。livef 只改更新系数为 0.30，三场景各三次，误差 P95 为 3.33–3.51°，每 50 ms 速度方向变化 P95 从 7.14–7.19° 降至 4.59–4.72°。livec 只切换自转曲线，运动窗口平均角速度约 4.978 rad/s。该分支更接近下位机的变换方式，但仍未量到实际关节更新频率。两个分支的补偿不能直接叠加。

### 判定口径

以下为本轮分析采用的仿真门槛，未作为实车放行条件。实际速度与整形后指令均不低于 0.10 m/s 时才计算方向差。以 20 Hz 采样的方向差绝对值 P95、连续运动帧方向变化绝对值 P95、云台相对切向误差绝对值 P95 各不超过 5° 为平顺条件。2.4 s 后实测角速度与设定差的绝对值最大 0.05 rad/s 以内。线速度峰值用 5 ms 物理步核查，阈值为 0.30 m/s 加 0.00001 数值容差。最小车身净空至少 0.10 m，最近路径采样点距离 P95 不超过 0.15 m。连续 10 个控制周期观测距终点不超过 0.035 m 且平移速度低于 0.02 m/s，另验末帧真实位置误差。没有要求停止自转。

41 组中，最终两种实现及其曲线组共 24 组满足上述全部指标。重复为相同输入复跑，未作独立随机噪声试验。livef 九组最小净空 0.150 m，横向偏差 P95 最大 0.1371 m，末帧位置误差最大 19.4 mm，转速峰值约 5.0009 rad/s，有微小动态超调。下一步若要对接生产链，先用同一时间轴核实上游关节采样、下游关节更新时间与速度保持位置，避免重复补偿。

## 复现

从本检出根目录执行。仅写入临时输出，未发布速度话题。默认本机独立域。各阶段使用同一份编译后的物理和优化器插件，变量位于 Python 层。

```bash
source /opt/ros/humble/setup.bash
cd pb2025_nav_bringup/config/simulation/wall_lab
out=$(mktemp -d)
export WALL_BUILD="$out/build"
cmake -S . -B "$WALL_BUILD" -DCMAKE_BUILD_TYPE=Release
cmake --build "$WALL_BUILD" -j2
python3 -m pytest -q test_spin_nav.py
python3 spin_matrix.py "$out/results"
python3 spin_replay.py "$out/results" "$out/joint" --joint
python3 spin_replay.py "$out/results" "$out/held"
```

渲染依赖 Pillow、Noto Sans CJK 和 FFmpeg。加载已有 Livox 消息环境后，新增 11 项测试和原 wall_lab 6 项测试全部通过。归档数据可解压后用 `python3 spin_matrix.py 解压目录 --reuse` 重新统计。回退仅需移除本轮四个仿真脚本和本目录两份记录，不涉及任何生产启动文件。
