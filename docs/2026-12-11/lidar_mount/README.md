# 2026-12-11 独立雷达支架联调

- 前视路径和平滑 yaw 参考的闭环对照涵盖直线、折线弯道、90° 重规划和限速压力工况。[仿真报告](lidar_mount_closed_loop_report.md) · [优化前后对比图](lidar_mount_closed_loop/yaw_error_comparison.png) · [原始统计](lidar_mount_closed_loop/results.json)
- 独立支架的实车数据覆盖手动零位标定、正方向和静态 TF 校正。[标定摘要](lidar_mount_yaw_20261211_QnED2O/calibration_summary.txt) · [静态 TF 验证](lidar_mount_calibrated_20261211_BVf0ao/verification.txt)
- 点云和初始 TF 的隔离回放结果另有记录。[感知链路排查](dec11_perception_review.md)
- 复现方式、实车联调边界和后续待测项见 [交接记录](handoff.md)。
