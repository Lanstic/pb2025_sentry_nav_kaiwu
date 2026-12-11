# 2026-12-11 独立雷达支架联调

- 第二、第三轮实车反馈已与离线结果核对。新增逐点时间对照、墙面对比图，以及 ROS 2 容器退出与全局关闭对照。[本轮报告](round2_round3_review.md) · [墙面对比图](lidar_mount_closed_loop/scan_timing_comparison.png)
- 独立支架闭环对照涵盖 1.5 kg 载荷、反馈延迟、圆角半径、末弯五次曲线、全路径平滑和 90° 重规划。[仿真报告](lidar_mount_closed_loop_report.md) · [末弯对比图](lidar_mount_closed_loop/final_transition_comparison.png) · [重规划对比图](lidar_mount_closed_loop/replan_connector_comparison.png)
- 独立支架的实车数据覆盖手动零位标定、正方向和静态 TF 校正。[标定摘要](lidar_mount_yaw_20261211_QnED2O/calibration_summary.txt) · [静态 TF 验证](lidar_mount_calibrated_20261211_BVf0ao/verification.txt)
- 点云和初始 TF 的隔离回放结果另有记录。[感知链路排查](dec11_perception_review.md)
- 实车核对状态、录包字段和复现方式见 [实车交接](handoff.md)。
