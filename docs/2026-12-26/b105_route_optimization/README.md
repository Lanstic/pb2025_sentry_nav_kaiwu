# b105 wp_save 路点优化（TDT nav-kit 方法）

目标：访问 `wp_save.csv` 全部 10 个路点，每点精确经过，途中不停车/不减速到 0，尽量缩短总时间。

## 方法

- **访问顺序**：对 10 个点做精确最短哈密顿路径（Held-Karp/TSP），按地图膨胀后可通行性校验段间直线。
- **前端搜索**：使用 `tdt-nav-kit` 的 `YAstar` 对每段做 A* 路径搜索与碰撞检查；当前 b105 地图所有直线段均无碰撞（真实路径均由原路点直接构成）。
- **后端平滑**：使用 `tdt-nav-kit` 的 `MinimumSnap`（6 阶、3 阶平滑、OSQP + 方形安全走廊），将每个原始路点设为强制位置约束（`autoCorridor=false`，零尺寸走廊），首尾速度约束为 0，中途路点速度自由；在 `0.40 m` 膨胀障碍地图上求解，碰撞段数为 0。
- 参数：`max_speed=1.8 m/s`，`max_acc=4.5 m/s²`，地图分辨率 0.05 m。

## 优化结果

- 原始 `wp_save.csv` 顺序长度：**38.732 m**
- 优化后顺序（原始 id）：
  `0 → 3 → 4 → 7 → 8 → 9 → 6 → 5 → 2 → 1`
  （等价反向：`1 → 2 → 5 → 6 → 9 → 8 → 7 → 4 → 3 → 0`）
- 平滑轨迹长度：**16.820 m**（比原顺序缩短约 **56.6%**）
- 平滑轨迹点数：91；每个原始路点到轨迹的最近距离：**0 mm**
- 最小原始地图障碍物距离：**0.618 m**（机器人半径 0.4 m）
- 最大曲率：约 **0.99 1/m**（按 1.8 m/s 估算侧向加速度约 3.2 m/s²，低于当前速度限制器 `lat_accel=4.0`）
- TDT MinimumSnap 求解：`success=1, iter=1, collision_segments=0`，求解耗时 <1 ms
- 当前速度限制器（1.8 档）模型下模拟整条轨迹约 **12.7 s**（实际时间取决于实车底盘/定位与速度限制器状态）

## 输出文件

- `~/maps/b105/wp_save_optimized.csv`：按优化访问顺序重排的 10 个原始路点（id 重新编号，保留原朝向、command 为空）
- `~/maps/b105/wp_save_smooth_route.csv`：`map` 系稠密平滑轨迹（91 点，`x,y`），供 `FollowPath` 连续跟踪
- `~/maps/b105/wp_save_smooth_route.json`：参数和指标摘要
- `docs/2026-12-26/b105_route_optimization/optimized_path.png`：轨迹可视化
- `tools/navigation_diagnostics/tdt_route_follow.py`：通过 Nav2 `controller_server` 的 `/follow_path` action 连续跟踪平滑轨迹，同时把同一轨迹发布到 `/plan` 供 `context_speed_limiter` 使用；不发布 `/cmd_vel` 或 `/cmd_shoot`

## 实车运行

先正常启动导航并完成 RViz 定位（b105 地图）：

```bash
bash ~/start_nav.sh map /home/paimiomio/maps/b105
```

然后执行轨迹跟踪（自动选择较近的轨迹端点方向）：

```bash
source ~/ros_ws/nav_releases/0257199-kkRjzgPn/src/tools/nav_env.sh
python3 ~/ros_ws/nav_releases/0257199-kkRjzgPn/src/tools/navigation_diagnostics/tdt_route_follow.py \
  $HOME/maps/b105/wp_save_smooth_route.csv
```

- 若想强制从文件起点开始：加 `--no-auto-direction`
- 若想反向跑：加 `--reverse`
- 路径通过 Nav2 `FollowPath` 连续跟踪，中间路点不会触发到达减速/停车；终点仍按正常到点逻辑减速。

## 实车运行记录（2026-12-26 23:16）

- 地图：`/home/paimiomio/maps/b105`，双雷达，默认 1.8 m/s RL 策略
- 起点：当时 RViz 定位位姿 `(-2.932, -2.680)`（home_site 房间），经 TDT 重新生成含跨房间门洞的完整平滑轨迹 `wp_save_smooth_route_current.csv`（121 点，23.46 m）
- 指令：
  ```bash
  python3 .../tdt_route_follow.py ~/maps/b105/wp_save_smooth_route_current.csv \
    --no-auto-direction --goal-timeout 60
  ```
- 结果：`FollowPath RESULT status=4 (SUCCEEDED) elapsed=21.26s`，最终 map 位姿约 `(1.052, -5.287)`（终点路点 1 附近）
- 反馈速度：平均约 1.57 m/s，最大约 1.97 m/s；日志无 backup/恢复动作；无 `/cmd_shoot` 发布
- 问题与修复：运行约 18 s 后 `controller_server` 持续报 `Extrapolation Error ... Requested time 1798298172.108`（长轨迹 FollowPath goal 使用发送时刻时间戳，超过 TF 缓存窗口）；已在 `tdt_route_follow.py` 把 FollowPath goal 路径时间戳改为 0，并增加 `--record-csv`。第二次验证运行因导航栈被外部停止（所有节点收到 SIGINT）而 0.64 s 后 ABORTED，此修复留待下次实车复测；当前导航栈已停止，无托管进程。
