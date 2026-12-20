# 双雷达实车部署记录 · 2026-12-20

目标：实车同时接入 MID360S（定位/导航主雷达）与 T100（近场补盲），部署完成后
**未启动导航、未开启小陀螺、未发送任何运动指令**。

## 网络与驱动

- Jetson 以太网 `enP8p1s0` 通过 NetworkManager 配置持久双地址：
  - `192.168.123.50/24`（MID360S）
  - `192.168.1.20/24`（T100）
- T100 驱动安装到 `~/t100_lidar_driver`（独立于 release，重启保留）；
  `mid360_fov.py --unlock` 在每次启动驱动前执行，恢复全周 FOV 与电机采样态。
- 话题分离：
  - MID360S：`/livox/lidar`、`/livox/imu`（Point-LIO / small_gicp 继续只用这条链）
  - T100：`/t100/lidar`、`/t100/imu`、`/t100/points`，frame 为 `t100_link`
- T100 安装外参作为静态 TF 加入 launch：
  - parent `gimbal_yaw`，child `t100_link`
  - xyz `[-0.0361237, -0.1491104, 0.3297917] m`
  - rpy 初始 `[0.78539816339745, 0, 0] rad`（绕 X +45°）
  - 2026-12-20 墙面静态标定后仅应用 T100 俯仰修正：pitch `+3.1848°`
   （`0.0555858891379824 rad`），保持 roll `+45°`、yaw `0°` 与平移不变；
   候选平移 X/Z/Y 未定版，Y 偏移需更多方位垂直墙复核后再决定。
- T100 点云转换**不经过** `odom -> base_footprint -> gimbal_yaw` 编码器 TF 链，
  而是直接使用 Point-LIO 的云台位姿 `/lidar_odometry`（`odom -> front_mid360`）
  与静态外参 `front_mid360 -> t100_link` 复合。这样底盘自转时两雷达配准只依赖
  刚性安装外参，不受 `sensor_scan_generation` 的 40 ms 关节回退影响。

## 导航接入

```text
T100 driver /t100/points (t100_link, 10 Hz)
  -> t100_cloud_adapter.py  (/lidar_odometry 云台位姿 + 静态外参 -> odom,
                             <=3.5 m, 高度 0.05–1.8 m, 0.08 m 体素)
  -> /t100/cloud_odom
  -> near_obstacle_detector.py (MID /cloud_no_self + T100 extra_topic 合并)
  -> /near_obstacle_cloud
       -> context_speed_limiter.py（限速/横向预警）
       -> local_costmap intensity_voxel_layer（新增观测源）
```

- MID360S 的 `/registered_scan`、`/cloud_no_self`、Point-LIO 与 small_gicp 输入不变。
- `start_nav.sh` 已切换默认 `SENTRY_NAV_DUAL_LIDAR=0`（单 MID360S 调试优先）；
  需要双雷达时显式设置 `SENTRY_NAV_DUAL_LIDAR=1` 启动 T100 驱动、近场适配器和
  近场合并。单雷达下 MID 近场检测仍保留。
- `nav_preflight.py` 增加 `--dual-lidar` 检查：驱动可执行文件、解锁脚本、适配器
  脚本以及局部代价地图 `near_obstacle_cloud` 观测源。

## 验证（不运动）

- `bash ~/start_nav.sh check`：双雷达默认配置通过；`SENTRY_NAV_DUAL_LIDAR=0` 回退通过
- 先验地图模式离线预检：通过
- 实车 T100 单独采集验证（隔离 ROS_DOMAIN_ID，仅传感器与静态 TF）：
  - `/t100/points` 10.0 Hz，约 17.9k 点/帧，frame `t100_link`
  - `/t100/cloud_odom` 9.99 Hz，约 1.7k 点/帧，frame `odom`，范围 ≤3.5 m
  - `/near_obstacle_cloud` 约 1.16k 点/帧，frame `odom`，距中心 0.75–3.0 m，
    高度 0.13–1.5 m
- 测试进程全部退出，UDP 端口释放，未产生运动指令。

备份目录：`/home/paimiomio/ros_ws/nav_releases/backup_dual_lidar_20261220-175414`
