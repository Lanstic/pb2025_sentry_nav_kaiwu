# 独立雷达支架实车交接

交接日期 2026-12-11。目标是在低速自转期间，让独立雷达支架的 `+Y` 尽量沿规划路径切线朝前。

## 实车记录与状态

- 实车手动标定时，支架 `+Y` 与底盘 `+Y` 对齐对应编码器 −1.3184°。俯视逆时针转动时，反馈增加 14.41°。关节反馈周期中位数为 19.993 ms。[标定摘要](lidar_mount_yaw_20261211_QnED2O/calibration_summary.txt)
- 只读 TF 支路按 −1.32° 零位校正，校正帧为 `independent_lidar_yaw_calibrated`。Jetson 静态录包中，898 帧关节角与 TF 逐帧对齐。该试验结束后，临时串口桥退出并释放了设备。[校正验证](lidar_mount_calibrated_20261211_BVf0ao/verification.txt)
- 最后一次现场反馈为 Jetson 电量耗尽。独立支架的实车结果覆盖手动标定和静态 TF 校验，载荷动态跟踪仍缺同时包含规划路径、底盘姿态与支架反馈的录包。此前设备核对只发现共用下位机的 `/dev/ttyACM0`，独立 yaw 执行接口待确认。

## 仿真交付状态

- 连续弯道保留前六弯半径 0.25 m 的圆角，末弯采用切入 31 mm、切出 58 mm 的五次 Bézier。在居中载荷 1.5 kg、±0.50 rad/s 自转和 20、80 ms 固定延迟下，四组仿真都在原末折点投影处进入 ±5° 稳定带，峰值为 11.97°–13.40°。整条路径统一应用五次曲线的对照在 20 ms 下峰值更高。[末弯对照](lidar_mount_closed_loop/final_transition_comparison.png) · [全路径对照](lidar_mount_closed_loop/whole_path_blend_results.json)
- 90° 重规划单独做接续。前进 120 mm 的曲线以 14 mm 侧移平行接出，接续段最大切线方向为 90°。平行方案的规划终点侧移 14 mm；回原目标方案在后续 1.88 m 渐进回中，全程最大切线方向为 90.80°。两种方案相对行驶切线的最坏角差均为 79.93°，按原始新路线评分时约为 90°。[重规划对照图](lidar_mount_closed_loop/replan_connector_comparison.png) · [逐旋向数据](lidar_mount_closed_loop/replan_connector_results.json)
- 仿真按独立支架几何和简化运动模型运行。载荷惯量、带载速率和总反馈延迟仍待实测。本轮成果尚未接入实车导航启动配置。[完整报告](lidar_mount_closed_loop_report.md)

## 复现与复测口径

在交接文件所在目录可复算最近一轮 90° 接续图和统计。其他工况的复现入口见报告。

```bash
python3 compare_lidar_replan_connectors.py lidar_mount_closed_loop
```

## 实车复测的数据口径

同一次录包中记录规划路径、底盘 TF、独立支架校正 TF 和关节角，并保留重规划发生时刻。角差分别按实际行驶切线与原始规划切线复算。恢复定义为进入 ±5° 并维持至少 0.25 s。路径偏差采用底盘到原路线的最近距离。离线测角脚本可按时间戳从 SQLite 录包导出角差、底盘角速度和路径距离。[录包测角脚本](measure_lidar_path_heading.py) · [感知链路记录](dec11_perception_review.md)

第二、第三轮附件记录的参考方向不同，且缺原始录包。本轮对照在独立台架上确认了时间错位、仅传输迟到和固定外参偏差的不同表现。复测感知时，可在独立台架采集同一面墙的静止与双向转动片段，保留点云逐点相对时间、原始 IMU、关节时间戳和静态 TF。若出现多进程消失，保留首次进程退出前后的两组 launch 日志及系统日志。[本轮报告](round2_round3_review.md)
