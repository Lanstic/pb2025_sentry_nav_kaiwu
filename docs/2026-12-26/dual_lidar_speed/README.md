# 双雷达优先与降速 RL 策略 · 2026-12-26

## 背景

- 实车对照（3Hz 自瞄、轻量记录器、低优先级自瞄）：
  - 单雷达 3Hz：defend → home 到点约 5.9 s，路径局部切线误差 mean -5.5° / std 10.6°，平均速度 0.99 m/s。
  - 双雷达 3Hz：home → defend 约 5.1 s、defend → home 约 7.3 s，均 status=4；defend → home 路径误差 -8.4° / 12.3°，平均速度 0.85 m/s。
  - T100 链路额外占用约 7%（驱动）+ 28%（`t100_cloud_adapter`）单核 CPU；`near_obstacle_cloud` 同时进入速度限制器和局部代价地图。
- 用户倾向默认使用双雷达，并接受速度稍微降低。

## RL 训练与对照

使用 `wall_lab/rl_speed_train.py`（轻量闭环代理环境，动作档位为速度等级，奖励含进度、时间、动态净空和碰撞）：

```bash
cd pb2025_nav_bringup/config/simulation/wall_lab
python3 rl_speed_train.py \
  --out ../../../../tools/speed_policy_dual_1p6.json \
  --episodes 15000 --seeds 42,43,44 \
  --levels "0.0,0.15,0.30,0.50,0.80,1.20,1.40,1.60"
```

- 最优种子 42，episode 12500，score -11.6，294 个状态。
- 原单雷达策略：`tools/speed_policy_1p8.json`，最高档 1.8 m/s。
- 新双雷达策略：`tools/speed_policy_dual_1p6.json`，档位 `0.0/0.15/0.30/0.50/0.80/1.20/1.40/1.60`。
- 在 start_nav 实际限速器参数（continuous T=0.05、floor=0.75、tau=0.35、jerk=8）下的代理闭环对照（`deployed_core_eval.txt`）：

| 场景 | 1.8 策略峰值 / 平均指令 / 时间 | 1.6 双雷达策略峰值 / 平均指令 / 时间 | 变化 |
|---|---|---|---|
| open | 1.59 / 1.34 / 2.80 s | 1.38 / 1.15 / 3.20 s | 峰值 -13%，指令 -14%，时间 +0.4 s |
| corner | 1.35 / 1.13 / 2.30 s | 1.27 / 1.07 / 2.40 s | 峰值 -6%，指令 -5%，时间 +0.1 s |
| low | 1.35 / 1.19 / 2.20 s | 1.20 / 1.01 / 2.50 s | 峰值 -11%，指令 -15%，时间 +0.3 s |

在训练器默认规则参数下两策略的 continuous 评估均通过 `open/corner/dyn_cross`；1.6 策略 open 时间 3.10 s（1.8 为 2.70 s），dyn_cross 6.60 s / 最小动态净空 0.200 m（1.8 为 7.00 s / 0.343 m）。

## 改动

- `tools/speed_policy_dual_1p6.json`：新训练的双雷达降速 RL 策略。
- `tools/start_nav.sh`：
  - `SENTRY_NAV_DUAL_LIDAR` 默认改为 `1`（双雷达优先；仍可显式 `=0` 回退单雷达）。
  - 后续按需求将默认速度档位恢复为最高档 `0.0,0.15,0.30,0.50,0.80,1.20,1.60,1.80` 及 `speed_policy_1p8.json`（双雷达默认策略沿用）；`speed_policy_dual_1p6.json` 保留可通过 `SENTRY_NAV_SPEED_POLICY_FILE` 显式使用。
  - 新增 `SENTRY_NAV_SPEED_POLICY_FILE` 覆盖；自定义 `SENTRY_NAV_SPEED_LEVELS` 时要求同时指定策略文件或使用 `rule`，避免 levels/Q 行不匹配。
- `tools/navigation_diagnostics/nav_preflight.py`：默认校验 `speed_policy_1p8.json` 和最高档 1.8，支持策略文件覆盖。

## 验证

- `pytest tools/navigation_diagnostics/test_speed_limiter.py -q`：27 passed
- `pytest tools/navigation_diagnostics/test_deployment.py -q`：8 passed
- `bash -n tools/start_nav.sh`：通过

## 实车复测（双雷达 + 1.6 策略）

配置：默认双雷达、`speed_policy_dual_1p6.json`（日志确认加载 294 个 Q 状态）、3Hz 自瞄低优先级、轻量记录器。两趟均到达且无恢复动作：

| 路线 | 结果 | 用时（动作/规划窗口） | 路径局部误差 | 平均/最高速度 | 平均/最高指令 | 云台 yaw 速率 |
|---|---|---:|---:|---:|---:|---:|
| home → defend | status=4 | 8.2 / 8.0 s | -12.8° / 16.5° | 0.75 / 1.59 m/s | 0.83 / 1.20 | -1.52 rad/s |
| defend → home | status=4 | 8.2 / 8.0 s | -7.8° / 16.3° | 0.80 / 1.25 m/s | 0.91 / 1.23 | -1.56 rad/s |

与之前双雷达 1.8 策略的同方向 defend → home 对照：用时 7.26 → 8.23 s（+13%），平均速度 0.85 → 0.80 m/s，最高速度 1.40 → 1.25 m/s（-11%），最高指令 1.36 → 1.23，路径平均误差 -8.4° → -7.8°。CPU 空闲率平均约 9.5%（最低 0），load average 约 23.6；全程 `/cmd_shoot` 发布者数为 0，自瞄 `autoaim_enable=true`、`engaged=false`。

数据：Jetson `/home/paimiomio/ros_ws/decision_ws/live_recordings/light_dual_1p6_1010/`。
