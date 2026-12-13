# 2026-12-13 短程限速与到点验收

本轮只在本机跑了 ROS 2 Humble、真实 Nav2 节点与 URDF 平面运动学闭环。未启动车辆、改写 Jetson 或下位机，未向实车发送目标或速度。本轮结果仅适用于仿真，实车复核仍暂停。

![同一轴向工况的速度与距离对照](comparison.png)

[20 条试验摘要](runs.csv) · [仿真节点参数回读](active.json) · [仿真入口](../../../tools/navigation_diagnostics/urdf_sim/run.py)

## 接手边界

- 上位机基于 waypoint_test 的 81787b6，下位机核对 fix/chassis-motion-telemetry 的 ad96f5a。隔离检出用于本轮工作。原工作区索引含 15 项，树为 f62ca8a50f9d5fc8a85f46a6de4d062bb5a4ec07。
- 本次交接提供了方向 +2.0°、三套位姿差 0 mm、TF 中位 31 ms。不同轮次数据应分开使用。[历史记录](../final_summary.md) 中有 +4.6° 及 33 ms。[USB 复核](../gimbal_usb_fix.md) 记录了 use_gimbal_manager:=False、+34.6° 指令对应 +34.0° 变化和 Fix1。上述均未在本轮重新实测。三套位姿一致只能说明内部一致性。
- 现有建图路径为 registered_scan → 圆柱过滤 → cloud_no_self → pointcloud_to_laserscan。默认过滤半径 0.50 m，高度窗口 0 至 1 m。与导航半径 0.40 m 分开。仿真本轮用已知空场地图，未验证点云、贴墙遮挡和 Point-LIO。
- Jetson 启动脚本按 ros_ws、ros_ws_chassis_trial、ros_ws_chassis_ds1210 顺序加载。末层安装配置、继电器、启动脚本和原验收脚本去除 CRLF 差异后与基线一致。未取得当前实车运行参数，不能将重启前的 (−0.36, 8.12) 当作实时定位。上次记录的起点代价 99、无路径、ABORTED 应单独排查。

## 模型和仿真范围

本机 27sentry_corrected_ros2.zip 内含 sentry_description/urdf/sentry.urdf，压缩包 SHA-256 为 ea99cc5c3f5f65d528e6ffc2561985a530d67e429ab984dbb3ab682cf2aad363。没有发现启动文件所依赖的 pb2025_robot_description。另一个 SCURM_SentryNavigation_go2 模型不匹配当前轮组。

[模型适配器](../../../tools/navigation_diagnostics/urdf_sim/model.py) 读取 CAD 关节轴和轮心高度。原轮心距 193 mm，原 yaw 原点约 (−55, −97, 214) mm，原雷达约 (−93, 106, 321) mm。仅在输出目录生成不含网格的诊断 URDF。轮心距按现场约值 230 mm，yaw 平面原点放在四轮中心，高度沿用已有静态补链的 200 mm。雷达位于左侧 150 mm、高 420 mm，采用 yaw 90°、pitch 60°，通过 robot_state_publisher 读回平移。front_mid360 表示 SDK 对齐后的虚拟帧，物理安装单列为 livox_physical。

初次自检发现 base_footprint → gimbal_yaw 重复发布。fake_vel_transform 的关节广播平移为零，与描述模型的 200 mm 竞争时读到雷达高度 220 mm。仿真将该节点的 TF 输出重映射到独立话题，由模型唯一发布机械链。实车脚本也存在静态补链与动态广播同名风险，未修改实车 TF，恢复前需确认发布者和 SDK 点云坐标约定。

真实节点包括 Theta*、BT Navigator、Controller Server、GoalApproachController 内的 MPPI、velocity_smoother、fake_vel_transform、chassis_drive。使用 5 cm 栅格、map 到 odom 恒等、静态层和膨胀层。缺少定制恢复子模块时使用标准 BackUp，出现恢复即判失败。锁定关节零位，继电器 mode=none，无自转，未验证默认启动脚本后续切入 spin 的行为。该模型没有 Gazebo 接触、轮胎打滑或电气限流。速度反馈由模型生成，不能充当独立实车真值。

## 单变量结果

前四组目标均为 1.5 m，依次沿 +Y 和斜向。表中每对数值按该顺序排列。轴向和斜向用各自的实际起点。

| 组 | 本次变化 | 反馈峰值 m/s | 成功时真值误差 mm | 停稳误差 mm |
|---|---|---|---|---|
| cad0 | 原合速度上限 0.40，比例 1，容差 150 mm | 0.412 / 0.548 | 123 / 125 | 103 / 102 |
| cad1 | 仅合速度上限改 0.30 | 0.412 / 0.412 | 130 / 116 | 112 / 91 |
| cad2 | 仅增加平移比例 0.70 | 0.288 / 0.288 | 132 / 125 | 115 / 108 |
| cad3 | 仅把容差改 55 mm | 0.288 / 0.288 | 48 / 34 | 39 / 27 |

**限速。** FollowPath.vx_max 与 vy_max 各为 0.30，分轴上限无法约束向量模长。平滑器输出 cmd_vel_nav2_result，当前 chassis 配置实际从 cmd_vel_controller 直接进入 fake_vel_transform，输出 cmd_vel_raw，再经继电器到 cmd_vel。基线斜向各级峰值为 0.415、0.415、0.400 m/s，平滑器旁路峰值 0.415。该链路不能依赖平滑器约束合速度或加速度。

下位机平移混合使用各轴正负单位系数。URDF 轮轴对应的滚动方向约为 ±45°。单位符号混合矩阵经轮组投影伪逆回算，平移增益约 1.414。0182cf5 修正了反馈换算，指令侧未同步归一化。[历史样本](../wheel_audit/README.md) live03_wheel1_defer 的指令峰值 0.300，重算反馈峰值 0.41163 m/s。采用 0.97 的近似轮速增益模拟这段稳态，另测 1.00。时间常数 113 ms 来自该旧样本的一阶近似。两者均非当前实车新标定。

[继电器](../../../tools/chassis_drive.py) 先限模再乘比例，保留角速度。默认比例 1.0。[启动脚本](../../../tools/start_nav.sh) 从首帧设置 0.30 和 0.70，移除运行时覆盖 0.40。0.70 略低于 1/√2，发布端模长至多 0.210。若将来固件自行归一化，须避免二次缩放。调参只覆盖经此继电器的指令，不能保证其他发布源限速。

**到点。** [旧记录](../stop_behavior_audit.md) 的大误差可由监控积压复现。旧逻辑一次 spin_once 后休眠 20 ms，四个订阅合计约 170 Hz。影子监控复用了队列深度和回调预算，未重复发送目标。cad0 轴向成功时读数差 802 mm，消息已旧 2.193 s，模型真值差 123 mm，末次非零指令后的第一条零值样本在返回前约 30 ms。仿真不支持把这次大误差归因于成功后继续驱动两秒，历史实车仍需原始时间戳核对。

BT 以 3 Hz 重规划。SimpleGoalChecker 在局部 odom 帧检查 base_footprint 与路径末点的位置和朝向，未要求已停稳。Theta* 路径末点有栅格偏差，本轮最大 35 mm。故 55 mm 是路径末点容差，实际相对用户目标的误差可更大。[chassis 配置](../../../pb2025_nav_bringup/config/reality/mppi_chassis.yaml) 只在此配置覆盖检查器。其他配置未改。

[验收脚本](../../../tools/navigation_diagnostics/accept_test.py) 改为最新样本、按里程计时间转换到 map、核对当前 action 结果和回调新鲜度。位姿年龄超过 125 ms 或反馈及指令超过 100 ms 则中止验收。要求误差 ≤75 mm，指令归零，反馈平移低于 0.02 m/s、转速低于 0.02 rad/s，持续 1 s。独立仿真调用成功时位姿年龄 44.1 ms、误差 51.6 mm，停稳后 40.0 mm。脚本没有整段通行检查和独立紧急停车功能，不能直接用作实车保护器。

## 判据、数据和复现

仿真验收门槛为当前 action 成功、无恢复、反馈峰值 ≤0.300 m/s、返回时真值误差 ≤100 mm、停稳误差 ≤75 mm、沿目标方向越过量 ≤20 mm、返回后 0.5 s 内反馈低于 0.02 m/s，最后 1 s 持续静止。cad3、cad4、cad5 和 short 的 14 条轨迹均通过。cad4 与 short 把增益提高到 1.00，cad5 采用 0.97。各组复测覆盖正反轴向与斜向，短程组距离 0.6 m。最大反馈 0.297 m/s，最大停稳误差 70.2 mm，无沿目标方向越过。未评估更高增益和实际刹停距离。

runs.csv 中速度列为平移模长峰值。result_m 和 legacy_m 分别为本次返回时的真值与影子监控读数。first_zero_s 为最终归零样本相对返回时间，stop_s 为最后一次反馈模长不低于 0.02 m/s 的相对时间，采样分辨率约 10 ms。完整采样另存本机压缩包。MPPI 与进程调度存在随机性，复跑比较门槛和分布。

在隔离检出的仓库根目录执行，需本机 ROS 2 Humble、Nav2、NumPy、PyYAML 和上述模型包。使用空闲的本机 ROS 域 186。每个输出目录须为新路径，前三组预期返回非零。不要在连接实车的 ROS 域运行。

```bash
source /opt/ros/humble/setup.bash
lab=$(mktemp -d)
colcon --log-base "$lab/log" build --build-base "$lab/build" --install-base "$lab/install" \
  --base-paths goal_approach_controller fake_vel_transform \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source "$lab/install/local_setup.bash"
python3 -m pytest -q tools/navigation_diagnostics
sim=tools/navigation_diagnostics/urdf_sim/run.py
python3 "$sim" "$lab/cad0" --limit .40 --scale 1 --tolerance .15
python3 "$sim" "$lab/cad1" --limit .30 --scale 1 --tolerance .15
python3 "$sim" "$lab/cad2" --tolerance .15
python3 "$sim" "$lab/cad3"
python3 "$sim" "$lab/cad4" --gain 1 --repeat 2
python3 "$sim" "$lab/cad5" --check-monitor --repeat 2
python3 "$sim" "$lab/short" --distance .6 --gain 1 --repeat 2
```

下次先核实实车静止状态、起点代价、地图范围、控制权和独立急停，再决定是否进行单项对照。保留遥控接管能力。实车上电、移动和部署均需另行报备。回退时保留本轮归档，继续使用原版本即可，设备上没有需要恢复的文件。
