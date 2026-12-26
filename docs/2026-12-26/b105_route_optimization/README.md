# b105 wp_save 路点优化（TDT nav-kit 方法，保持原顺序）

目标：**严格按照 `wp_save.csv` 原始顺序 0 → 1 → 2 → 3 → 4 → 5 → 6 → 7 → 8 → 9 经过每个路点**，途中不停车，尽量缩短总时间。（之前尝试过重新排序访问被否定，已恢复原顺序约束。）

## 方法

- 顺序固定为 `wp_save.csv` 原顺序，不做重排。
- **前端搜索/碰撞校验**：`tdt-nav-kit` 的 `YAstar` 对相邻路点做 A* 搜索并验证直线段无碰撞。
- **后端平滑**：`tdt-nav-kit` 的 `MinimumSnap`（6 阶、3 阶平滑、OSQP + 方形安全走廊），每个原始路点设为精确位置约束（`autoCorridor=false`，零尺寸走廊），首尾速度约束为 0，中间路点速度自由；`max_speed=1.8 m/s`、`max_acc=4.5 m/s²`；障碍膨胀 0.40 m（机器人半径 0.4 m）。

## 优化结果

- 原始顺序折线长度：**38.732 m**
- 平滑轨迹长度：**40.671 m**（91 点；绕角平滑增加约 5%）
- 10 个原始路点全部精确经过（最近距离 0 mm），中间路点速度约 1.0–1.4 m/s、不会停 0
- 最小障碍物距离：**0.600 m**
- 最大曲率：约 **2.05 1/m**（在 1.8 m/s 上限下由速度限制器曲率上限自动限速，不触发停车）
- 速度限制器/侧向加速度模型下模拟整条轨迹约 **23.2 s**（仅估算，实际取决于实车底盘/定位）
- TDT 求解：`success=1, iter=1, collision_segments=0`，求解耗时 <1 ms
- 可视化：`optimized_path.png`（绿点为原顺序 0..9，红线为平滑轨迹）

## 输出文件

- `~/maps/b105/wp_save_smooth_route.csv`：map 系稠密平滑轨迹（91 点，`x,y`），从原路点 0 开始到 9 结束
- `~/maps/b105/wp_save_optimized.csv`：原顺序路点副本（未重排）
- `~/maps/b105/wp_save_smooth_route.json`：参数/指标摘要
- `tools/navigation_diagnostics/tdt_route_follow.py`：经 controller_server `/follow_path` 连续跟踪轨迹，同时向 `/plan` 发布同一路径供速度限制器使用；不发布 `/cmd_vel` 或 `/cmd_shoot`

## 实车运行方式

先启动导航并在 RViz 定位：

```bash
bash ~/start_nav.sh map /home/paimiomio/maps/b105
```

如果机器人从路点 0 附近开始，直接执行：

```bash
source ~/ros_ws/nav_releases/0257199-kkRjzgPn/src/tools/nav_env.sh
python3 ~/ros_ws/nav_releases/0257199-kkRjzgPn/src/tools/navigation_diagnostics/tdt_route_follow.py \
  $HOME/maps/b105/wp_save_smooth_route.csv --no-auto-direction
```

如果机器人不在路点 0 附近（例如在 home_site 房间），需要先用定位位姿拼接到路点 0 的 A* 接近段重新生成轨迹，再执行；可通过 `--record-csv` 记录实际轨迹并核验每个路点的最近通过距离。

## 说明

- 之前一次实车运行访问顺序为优化后的重排顺序，不符合“按原顺序经过每个路点”的要求；该次结果仅验证跟随器可用，不能作为本次路点任务结果。
- `tdt_route_follow.py` 已将 FollowPath goal 路径时间戳设为 0，避免长轨迹运行超过 TF 缓存后出现 `Extrapolation Error`。
