# 独立雷达支架导航联调交接

交接日期 2026-12-11。目标是在低速自转期间，让独立雷达支架的 `+Y` 尽量沿规划路径切线朝前。

## 当前结果

- 实车手动标定时，支架 `+Y` 与底盘 `+Y` 对齐对应编码器 −1.3184°。俯视逆时针转动时，反馈增加 14.41°。关节反馈周期中位数为 19.993 ms。[标定摘要](lidar_mount_yaw_20261211_QnED2O/calibration_summary.txt)
- 只读 TF 支路按 −1.32° 零位校正，校正帧为 `independent_lidar_yaw_calibrated`。Jetson 静态录包中，898 帧关节角与 TF 逐帧对齐。该试验结束后，临时串口桥退出并释放了设备。[校正验证](lidar_mount_calibrated_20261211_BVf0ao/verification.txt)
- 仿真使用 ±0.50 rad/s 低速自转和 0.50 m/s 巡航档。采用 0.12 m 前视路径、0.10 s yaw 滤波及 0.65 参考角速度前馈后，顺时针弯道角差峰值为 18.69°，逆时针为 19.55°。最后一个折点恢复到 ±5° 分别用时 0.10 s 和 0.07 s。直线结果与基线一致。[闭环报告](lidar_mount_closed_loop_report.md) · [对比图](lidar_mount_closed_loop/yaw_error_comparison.png)
- 90° 重规划的实际瞬时角差仍约 90°，恢复分别用时 1.09 s 和 0.75 s。平滑后 yaw 参考的单步峰值从 90° 降到 1.72° 和 2.86°。0.65 rad/s 支架速率上限的压力工况仍无法在结束前重新对齐。[完整仿真统计](lidar_mount_closed_loop/results.json)

## 复现与复测口径

在交接文件所在目录运行下列命令。它会重算基线、优化版、压力工况和对比图，无需启动 ROS。

```bash
python3 lidar_mount_closed_loop.py lidar_mount_closed_loop
```

评分始终使用原始路径切线。恢复定义为角差进入 ±5° 且维持至少 0.25 s。底盘位置、雷达 `+Y` 和路径应在相同坐标系内比较。离线脚本按路径和 TF 的时间戳配对，可从含 `/plan`、`/tf`、`/tf_static` 和校正帧的 SQLite 录包导出误差及底盘自转速度。[录包测角脚本](measure_lidar_path_heading.py)

## 下一轮边界

这轮只改了离线仿真和文档。仿真使用保存的 Nav2 路径几何，没有运行 MPPI、点云避障或实车联动。生产启动脚本、固件和导航配置没有应用这组参数。

上次设备核对只发现共用下位机的 `/dev/ttyACM0`，尚未确认独立的支架执行接口。后续独立支架验证还需要带载相对角速度、角加速度、端到端延迟和可用转角范围。实测后可用相同脚本更新模型，再对比直线、弯道和重规划。Point-LIO 与 TF 的行驶中延迟仍按原排查单独跟踪。[感知链路记录](dec11_perception_review.md)
