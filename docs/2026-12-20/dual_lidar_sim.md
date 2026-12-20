# 双雷达（MID360S + T100）闭环仿真 · 2026-12-20

本轮把 `~/27sentry_v2_ros2` 中校正后的双雷达安装关系和 T100 实测扫描方向缓存接入
`wall_lab/full_chain_lab.py`，在现有 1.2 m/s 连续 RL 策略、3 rad/s 自转、90 ms
里程计延迟和近场障碍检测/横向预警条件下做闭环对比。仅仿真，未部署实车。

## 实现

- `scene.py`
  - 新增 T100 安装点 `T100_MOUNT=[-0.0361,-0.1491,0.3298]`（米）与缓存加载
    `load_t100_cache()`（读取 `full.npz` / `boot.npz` 的 100 帧方向与自遮挡掩码）。
  - 将 `World.scan` 的公共射线求交重构为 `_scan_rays`，新增 `scan_t100()`。
  - MID360S 原链保持不变（旧 420 mm 安装与原始 bag 方向）。
- `full_chain_lab.py`
  - 新增 `--dual-lidar`、`--t100-cache-dir`、`--t100-mode full|boot`、
    `--t100-stride`（默认 8，控制送入下游的点密度）。
  - 每帧扫描把 MID360S 与 T100 点云合并后走生产的 self-filter / terrain_map /
    near_obstacle_detector / 限速器 / Nav2 链路；summary 输出 `dual_lidar`、
    `t100_mode`、`t100_points_mean/max`。
- `test_wall.py`：新增 T100 安装点/遮挡掩码/缓存加载单元测试（15 passed）。

## 结果（1.2 m/s 连续 RL，`--scan-stride 16 --near-detector`）

| 试验 | 结果 | 用时 s | 最小动态净空 m | 绕行比 | 峰值实际速度 m/s |
|---|---|---:|---:|---:|---:|
| 单 MID360S，无俯仰（基线） | 碰撞 | 7.57 | -0.400 | 1.068 | 1.151 |
| 双雷达 full，stride 8 | 通过 | 32.42 | 0.541 | 2.594 | 0.610 |
| 双雷达 full，stride 4 | 通过 | 32.83 | 0.482 | 2.655 | 0.611 |
| 双雷达 boot，stride 8 | 碰撞 | 20.99 | -0.213 | 1.867 | 1.151 |
| 双雷达 full，stride 8，空旷 | 通过 | 5.02 | —（静态净空 2.099） | 1.003 | 1.151 |

说明：stride 1（每帧约 6000 个 T100 点）在仿真中会让 `terrain_analysis` 处理滞后并
保留过期动态障碍点，导致机器人被旧点卡住；使用 `--t100-stride 8`（总点数约 1.5k/帧，
与单雷达 `--scan-stride 16` 的下游密度接近）后通过。`boot` 模板有方位盲区，不作为
默认模式。横穿场景下双雷达能更早看到 0.9 m 障碍，但绕行更保守、用时更长。
