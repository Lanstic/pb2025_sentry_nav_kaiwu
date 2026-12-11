# 关键部署项：point_lio `use_imu_as_input = True`

> 2026-12-11 实车验证成功。**必须手动应用** —— `point_lio` 是 git submodule，配置不在主仓库里。

## 为什么必须改

仿真第三轮报告的 P0 结论，实车已完整验证：

| 指标 | 改前（False） | 改后（True） |
|---|---:|---:|
| `/cloud_registered` 延迟（中位） | 250 ms | **65 ms** |
| P95 | 310 ms | **126 ms** |
| point_lio CPU | 96.5% | **71.2%** |
| 建图质量 | 自转时糊、把车标成障碍、planner 报 `obstacle` | **干净走廊**（空闲 16490→21623、障碍 660→1062 正常扩展） |
| `/odometry` | 47 Hz 但偶发断流 | 47 Hz，最大间隔 46~270 ms，**零 >300 ms** |

**结论：`自转时建图糊` 的真正根因是 Point-LIO 没有用 IMU 直接传播状态**，
云台摆动只是加剧因素（已另行修复）。

## 部署命令（两个位置都要改）

```bash
# 1. 实际加载的安装副本
sed -i 's/use_imu_as_input: False/use_imu_as_input: True /' \
  ~/ros_ws/install/point_lio/share/point_lio/config/mid360.yaml

# 2. submodule 源码（避免下次 colcon build 覆盖回去）
sed -i 's/use_imu_as_input: False/use_imu_as_input: True /' \
  ~/ros_ws/src/pb2025_sentry_nav_kaiwu/point_lio/config/mid360.yaml

# 3. 重启
bash ~/start_nav.sh
```

## 验证方法

```bash
# 延迟应降到 ~65 ms（改前 250 ms）
ros2 topic echo /cloud_registered --once | head -3   # 看 header.stamp

# 静止 30 s 后看地图：应该是干净走廊，而不是扇形拖影
# 然后 `bash ~/start_nav.sh rviz` 用人眼看
```

## 备份

改动前已在 Jetson 上留了 `mid360.yaml.bak_before_imuinput`（两个位置都有），
需要回退时直接 `cp` 回去。

## 顺带：另一项已部署的修复

`rviz_launch.py` 里原本注册了「RViz 退出 → Shutdown 整个 launch」，
导致 RViz 崩溃/关闭时把 driver、point_lio、nav2 一起带走（今天 4 次崩溃的根因）。
已在 `214bdaf` 中移除，部署方法：

```bash
colcon build --packages-select pb2025_nav_bringup
# 或直接拷贝 launch 文件到 install 副本
```

注意：修复后 RViz 应当**单独启动**（`rviz2 -d <config>`，不要放在导航 launch 里），
这样它崩了也不影响导航。
