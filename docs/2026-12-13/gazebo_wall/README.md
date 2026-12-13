# 2026-12-13 Gazebo 贴墙与拐角闭环

## 结论

在常规墙面和拐角里没有复现自然丢帧。人为去掉沿行进方向的墙面约束后，里程计仍以约 20 Hz 更新，位置却能漂移近 90 cm，单步残差始终小于 5 cm。只盯话题频率或单帧跳变会漏掉这种持续漂移。这个实验给出了一个可检验的原因，实车是否发生同类退化仍要用同步数据验证。

本轮仅改动仿真入口和隔离试验代码。未连接 Jetson、未调用实车、未发 ROS 速度命令、未改默认实车参数或下位机。主仓库 waypoint_test 的 HEAD 为 d293832，落后已有的 origin/waypoint_test 20 个提交。未做拉取、合并或提交。原有 15 个暂存文件的索引树保持 f62ca8a50f9d5fc8a85f46a6de4d062bb5a4ec07。

[全部 85 次结果](runs.csv) · 16,134 帧逐帧压缩记录保留在本机同目录的 traces.csv.gz · [试验代码](../../../pb2025_nav_bringup/config/simulation/wall_lab)

![同种子下位置误差、停车恢复和自转收敛](comparison.png)

## 试验判据和结果

下列门槛用于筛选仿真方案，不构成实车许可。每个重复组用种子 42、43、44。表中取三次各自 P95 的最大值、全组最小净距和最大终点残差，不把不同运行的帧混算。每个候选均从相应对照只改一项，组合项保留中间组。各场景采用各自候选，未验证全套参数合并使用。

- 定位按扫描结束时刻与插值真值对齐。水平位置误差 P95 不超过 5 cm，峰值不超过 10 cm，误差向量相邻差的模不超过 5 cm，无漏帧、时间戳间隔不超过 125 ms，末帧脱离轮速回退。原始协方差全零，不作精度证据。
- 常规路线还要求全局网格余量为正、车身对墙净距至少 10 cm、速度达到 0.54 m/s 的累计时间至少 2 s、平移超过 0.35 m/s 时云台 +Y 对终点的绝对角误差 P95 不超过 6°。自转组需同时满足 4.8 rad/s 和 0.54 m/s 至少 2 s。终点真值残差不超过 15 cm，线速度小于 0.03 m/s，角速度绝对值小于 0.05 rad/s。进入保护停车的路线不计为无中断完成。朝向统计不覆盖静止和低速收尾。
- 故障组分别考察检测、停稳、恢复条件和能否重新到达。持续缺测时不得自动恢复。单次测试的受控停车和无中断定位分别判定。

| 工况及单项修改顺序 | 位置 P95 cm | 最小净距 cm | 目标角 P95 ° | 最大终点残差 cm | 常规通过 |
|---|---:|---:|---:|---:|---:|
| 平行贴墙，基线 → 轮速一致性保护 | 5.65 → 4.68 | 15 → 15 | 3.05 → 2.56 | 6.87 → 6.17 | 1/3 → 3/3 |
| 斜向接近，基线 → 同一保护 | 5.27 → 3.56 | 18.56 → 18.61 | 3.38 → 2.46 | 8.04 → 8.47 | 2/3 → 3/3 |
| 内角，基线 → 同一保护 | 2.15 → 1.47 | 15 → 15 | 4.81 → 4.75 | 9.19 → 9.50 | 3/3 → 3/3 |
| 外角，基线 → CostCritic 权重 6 → 8 → 仅提高朝向增益 | 5.50 → 3.84 → 4.81 → 3.79 | 8.88 → 9.66 → 10.42 → 10.36 | 7.62 → 7.77 → 7.69 → 5.96 | 9.28 → 7.36 → 7.45 → 8.48 | 0/3 → 0/3 → 0/3 → 3/3 |
| 内角叠加自转，基线 → 补偿指令相位 → 仅提高朝向增益 | 1.31 → 1.92 → 2.00 | 15 → 15 → 15 | 9.76 → 7.22 → 5.53 | 18.31 → 9.40 → 8.89 | 0/3 → 0/3 → 3/3 |
| 极近墙初始净距 5 cm，基线 → 一致性保护 | 4.65 → 4.66 | 5 → 5 | 3.63 → 4.18 | 9.97 → 9.65 | 均不通过净距门槛 |

自转基线终点停滞，仿真 11 s 到时角速度仍约 5 rad/s。单独提高朝向增益仍未停转。单独补偿相位可停稳，但未通过朝向门槛。组合组线速度 P95 约 0.599 m/s，角速度 P95 约 5.000 rad/s，两者同时超过门槛 5.60 s，末帧角速度绝对值低于 0.001 rad/s。定位 P95 有小幅上升。外角单独提高朝向增益后净距最差为 8.69 cm。最终外角候选只比净距门槛多 3.63 mm，缺少实车余量证据。

## 退化和接收中断

1. plane 组在运动后 1.8 至 3.6 s 仅保留右墙和水平面。基线首次位置误差超过 10 cm 在 2.25 至 2.30 s，约在 x 为 −0.07 m、y 为 1.20 m 处。三次峰值为 83.96、90.00、83.94 cm，最大相邻误差变化 4.17 cm。沿墙方向失去约束会积累误差，即使恢复回波也可能沿用错误地图。
2. 只切换 Point-LIO 的 use_imu_as_input 后最差峰值为 19.72 cm，仍不达标。种子 42 的单独杠杆臂补偿仍有 77.05 cm 峰值。仅将抽点间隔 8 改为 4、表面体素 0.20 改为 0.10 m、IMU 加速度测量协方差 0.1 改为 0.01 的三次独立试验分别在 8.75、8.70、9.30 s 出现仿真接触，立即结束并保留失败记录。未推广这些改动。
3. gate 只在反馈侧引入轮速预测与点云里程计一致性检查。常态采用 10% 位置创新，偏差超过 3.5 cm 时锁定回退，连续 3 帧小于 2 cm 才解除。最差反馈峰值降至 5.15 cm，但三次结束仍依赖轮速，回退最长 6.2 s，不能视为恢复。guard 在此基础上使持续不一致 0.5 s 触发停车。最终常规场景未触发误停车。
4. relock 在 guard 上仅增加已知地图的平移重定位。停稳后以实收模拟点云和轮速先验对齐两组正交墙面，每方向至少 80 点、跨度至少 0.45 m，连续 5 帧偏移变化小于等于 2.5 cm 才修正反馈平移。检测及恢复不读取注入时刻、射线命中类别或真值位置。三次分别在 1.95 至 2.05 s 检出，2.45 至 2.55 s 触发停车，2.75 至 2.85 s 降至 0.03 m/s 以下，均在 5.65 s 锁定，5.75 s 恢复运动，最终停稳。原始峰值仍有 45.29 至 59.34 cm，校正后峰值不超过 3.95 cm，最小净距 15 cm，最大目标残差 8.02 cm。判为停车恢复通过，无中断定位未通过。该策略依赖准确的已有正交墙面地图，不适合直接用于初始建图。
5. blocked 从 1.8 s 持续退化到 14 s。三次均保持停车，未误重启。gap 在内角接收端单独屏蔽 5 帧，消息头最大间隔 300.00 至 300.02 ms，年龄最大 284.06 ms，按失效处理。其余组最大消息头间隔 51.90 ms。该注入只验证消费者的处理，不代表复现了实机 DDS 故障。

## 模型、参数来源与局限

- [原 Gazebo 入口](../../../pb2025_nav_bringup/launch/rm_navigation_simulation_launch.py) 的原路径依赖外部模拟器，采用 Velodyne 风格 32 线点云，默认配置半径 0.2 m。新增 wall_bench 互斥模式默认关闭。启用时用 Gazebo Fortress 6.17.1 物理服务器和 SDF 插件替代外部场景，跳过普通导航图、手柄和 RViz。ros2 launch 后台只运行基准程序与本地 Point-LIO。速度直接传入 Gazebo 插件，ROS 只承担合成传感器和估计量传输。ROS 仅本机回环，独立域、命名空间及 Gazebo 分区。
- [params.yaml](../../../pb2025_nav_bringup/config/simulation/wall_lab/params.yaml) 取已验证提交 53fcc7e 的 reality/nav2_params.yaml 与 mppi_chassis.yaml。Point-LIO 初始 4000 点，抽点间隔 8，盲区 0.5 m，表面和地图体素均 0.2 m，按扫描结束发布。MPPI 直接调用 Humble Nav2 mppi::Optimizer，Omni，20 Hz，30 步，600 个样本。输入为预置路径和已知矩形障碍的 5 m 滚动栅格，10 Hz 更新、5 cm 分辨率、半径 0.40 m、膨胀 0.85 m、系数 4。模拟测试器对平移向量限幅 0.60 m/s。未运行完整 Nav2 生命周期、动态感知层、全局重规划、SLAM 扩图或原到点包装器。MPPI 求解时间 P95 各轮最高 4.82 ms，仅代表本机。
- 模型的中心 yaw 关节随底盘旋转，云台 +Y 指向终点。侧装雷达相对中心前 0、左 150、离地 420 mm，旋转为 yaw +90°、pitch +60°。旧静态录包每点已由 SDK 旋转，剥离旧 120/400 mm 平移，保留射线方向、线号、点内时间和历史有效射线缺口，再按新安装位置重算墙面、地面及天花板交点。仿真使用解析射线，不等价于完整 Livox 光学模型。点云 20 Hz，IMU 200 Hz，含旋转杠杆臂。量程噪声标准差假设 8 至 16 mm，掠入射按角度丢点。
- power2 本地实测的消息年龄中位数为点云帧首 52.03 ms、IMU 1.62 ms、关节 3.12 ms、里程计 27.15 ms，里程计 P95 35.91 ms。模型按 50 ms 积扫、50 Hz 关节采样、末点后 27.15 ± 5.3 ms 截断高斯延迟和附加 50 ms 执行延迟近似。未逐包重放通信，未逐项注入 IMU 和关节传输延迟。单次短行程首个非零指令至明显反馈约 78 ms，无法分离通信延迟与机械响应。
- Gazebo 采用无重力平面等效牵引，5 ms 步长、20 kg、偏航转动惯量 1.6 kg·m²、平移一阶时间常数 60 ms、加速度上限 4.5 m/s²、角加速度上限 5 rad/s²、转速目标上限 5 rad/s，轮速模型含 1.5% 比例偏差和 0.012 m/s 噪声。后者均为试验假设或配置上限，未标定独立轮接触、打滑、供电饱和和高速云台带宽。相位补偿按测得角速度预测至指令保持中点，朝向比例增益 4 → 7，均仅在仿真生效。
- 地图范围固定为 power2 记录的 [−10.3384, 10.2616] × [−1.7099, 6.5901] m。全局边缘指标取估计和真值对外框扣半径后的较小值，全组最小 1.189 m。四周 1 m 未知扩边不计作物理净距，净距另按每个动力学步到障碍轮廓扣半径计算。场地墙面位置是合成几何，不是现场测绘。初始 5 cm 组仅用于极限探测。
- 固定了传感器、轮速与延迟噪声种子，进程调度、DDS 和优化器仍可能产生小差异。按仿真时间推进，真实计算墙钟时间不等于消息年龄。全部结果来自最后版本的对应模式。早期仅看线速度的自转结果未纳入。退化组从 11 s 延长至 14 s 用于观察恢复停车，未改变输入速度和停止标准。

## 本机复跑与回退

需要本机的 Humble、Gazebo Fortress 开发库、Nav2 MPPI、已编译的离线 Point-LIO 和历史录包。每次使用新的输出根目录，重复的试验名会拒绝写入。下面运行一组内角基线和一次退化恢复。收集整套矩阵时可按 runs.csv 中的 case、mode 和 seed 分别传参，保存每次启动输出为结果根目录中的 case-mode-seed.log。summarize.py 汇总完整矩阵并绘图。

~~~bash
cd ~/ros_ws/pb2025_sentry_nav_kaiwu
source /opt/ros/humble/setup.bash
diag="$HOME/ros_ws/pb2025_loopback_ws/diagnostics"
replay="$diag/live_20261212/replay"
source "$replay/install/local_setup.bash"
export WALL_BAG="$diag/jetson_static_20261209_214830/bag/bag_0.db3"
export WALL_LIO="$replay/install/point_lio/lib/point_lio/pointlio_mapping"
work=$(mktemp -d)
export WALL_BUILD="$work/native" WALL_RESULTS="$work/results" WALL_DOMAIN=188
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="$WALL_DOMAIN"
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER
lab="$PWD/pb2025_nav_bringup/config/simulation/wall_lab"
mkdir -p "$WALL_RESULTS"
cmake -S "$lab" -B "$WALL_BUILD" -DCMAKE_BUILD_TYPE=Release
cmake --build "$WALL_BUILD" -j2
colcon --log-base "$work/log" build --paths pb2025_nav_bringup --symlink-install \
  --build-base "$work/build" --install-base "$work/install" --cmake-args -DBUILD_TESTING=OFF
source "$work/install/local_setup.bash"
python3 -B "$lab/test_wall.py"
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  wall_bench:=true wall_case:=inner wall_mode:=base wall_seed:=42 \
  2>&1 | tee "$WALL_RESULTS/inner-base-42.log"
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  wall_bench:=true wall_case:=plane wall_mode:=relock wall_seed:=42 \
  2>&1 | tee "$WALL_RESULTS/plane-relock-42.log"
~~~

离线 bag 的 SHA-256 为 0355a86fb5ea23a6c48537a38940ca86117e1ae4b0fbaaa1bd458ac1a48fcbce，Point-LIO 二进制为 a7f7660b8e63c44445093d283626bc7781e6f8e65297c55e2830baeef3473daa。回放二进制启动时会重开其编译目录下的三个空日志文件。本次确认前后都是空文件。原始运行目录为 /tmp/pb_wall_verified，临时目录不保证持久，交接以本目录压缩轨迹和汇总为准。

- 关闭本轮专用终端即可退出独立安装环境。原入口默认 wall_bench 为 false，默认实车启动文件没有变更。仿真回退使用 wall_mode:=base，保留已存试验结果。禁止对有暂存文件的主仓库做整树重置。
- 轨迹中 t 为运动后秒数，lio_stamp 含 1.6 秒静态预热，位置和距离为 m，角速度为 rad/s，yaw_err、goal_err、base_err 为度。err 是反馈与真值的水平误差，raw_err 是原始里程计误差。nx、ny、nz 是按模拟命中面统计的盲区外点数，仅供诊断。age 使用秒，mppi_ms 使用毫秒。route 为常规无中断路线判定，故障恢复和极限组需另看 held_end、halted_at、fix_times 及 settled。
- 下一步若衔接实机，优先只读记录点云、对齐 IMU、轮速、关节和 Point-LIO，核对沿墙方向回波减少与轮速创新是否同时出现，并用独立位置参考确认漂移。本轮未进行实车运动或同步。任何后续切换须先明确实车改动范围及动作，现场确认静止、围挡净空和急停值守。定位中断、反馈失配、余量不足或现场人员进入时中止并恢复到原配置。当前不将仿真限速、自转、滤波或地图修正方案下发实车。
