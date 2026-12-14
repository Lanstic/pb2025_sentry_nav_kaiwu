# Jetson 导航入口部署记录 · 2026-12-15

## 入口和适用范围

Jetson 的 `~/start_nav.sh` 通过符号链接指向 `~/ros_ws/nav_releases/0257199-kkRjzgPn/src/tools/start_nav.sh`，对应仓库 [tools/start_nav.sh](../../tools/start_nav.sh)。入口通过真实文件路径找到同目录的环境和诊断脚本，不能单独复制主脚本到家目录。发布目录名中的 0257199 表示构建基线。脚本和地面过滤更新已单独同步。

加载主工作区后叠加独立发布目录，核对 bringup、fake_vel_transform、goal_approach_controller、loam_interface 和 sensor_scan_generation 的包路径。未修改主工作区源码、旧 trial 目录、系统 SDK 或下位机。上一轮 [SLAM 测试](slam_corridor/README.md) 记录了静态采样时的临时 TF 和未知区域。正式入口依靠编码器提供动态关节 TF，不复用固定关节角。

默认使用在线 SLAM 和 chassis MPPI，左偏 150 mm，高 420 mm，pitch 60°、yaw 90°。保留首帧拟合检查、近场及外圈地面过滤、代价地图未知边界。禁用静态诊断的五帧合并。Point-LIO 遵循配置中的点云保存开关。关闭自动自转、云台跟踪和手柄遥控，未发送开机目标。MPPI 平移分量和继电器合速度限幅均为 0.30 m/s，继电器按 0.70 缩放。没有启用离线 3 rad/s、0.50 m/s 候选参数。

## 使用

- `bash ~/start_nav.sh check` 仅做离线预检，不打开串口或启动节点。
- `bash ~/start_nav.sh` 启动驱动与导航。首次联机应断使能、保持静止并由现场人员值守急停。可用 `bash ~/start_nav.sh rviz` 同时启动 RViz。
- `bash ~/start_nav.sh status` 采样运行中的话题、TF、生命周期和代价地图。未运行时返回非零。启动时先核查健康状态和 /cmd_vel 发布者，再启动继电器。该检查不验证车辆运动范围内的净空。
- `bash ~/start_nav.sh stop` 只处理本入口记录且进程启动时间一致的 PID。日志在 `~/.local/state/sentry_nav/latest/`。关停后核对物理静止状态、进程与设备占用。

## 校验与回退

部署前保存原入口并核对 SHA-256。新入口通过 Bash 语法、干净环境预检、启动参数解析和源码与安装文件校验。健康检查以本机隔离合成数据验证，未在本次部署中打开实车串口、启动导航、使能或发出运动指令。−Y 为物理盲区，+Y 的 SLAM 覆盖仍不足，尚未放行移动测试。

原入口及替换前的继电器保存在 Jetson `~/.start_nav.backup.20261215.rYu0VrDi/`。旧入口使用不同外参并含自动自转逻辑，回退前必须停栈并断使能。若恢复原入口，应将备份复制到家目录下的新临时文件后用 mv -T 替换符号链接，避免沿链接覆盖发布目录文件。切换后先运行 bash -n 检查语法，不直接启动旧入口。
