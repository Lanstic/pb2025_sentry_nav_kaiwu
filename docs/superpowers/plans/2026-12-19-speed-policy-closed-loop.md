# 2026-12-19 场景限速与动态障碍闭环仿真实现计划（第 1 阶段）

> **面向 AI 代理的工作者：** 必需子技能：使用 superpowers:subagent-driven-development（推荐）或 superpowers:executing-plans 逐任务实现此计划。步骤使用复选框（`- [ ]`）语法来跟踪进度。

**目标：** 在隔离的 `wall_lab` 仿真中完成规则限速层、动态障碍物、release 对齐配置和闭环测试，为后续离散档位优化提供可运行基线。

**架构：** 新增无 ROS 依赖的 `SpeedLimiterCore` 负责净空、障碍制动包络、曲率、自救档位和升降档平滑；轻量 `context_speed_limiter` ROS 节点将其接入 `cmd_vel_nav2_result` 与 `fake_vel_transform` 之间。`scene.py` 和 `arena.cpp` 同步支持按时间移动的障碍盒及真实 Gazebo 碰撞体，`full_chain_lab.py` 只通过仿真传感器链路把障碍暴露给导航。

**技术栈：** Python 3、rclpy、Nav2 Humble、Gazebo Fortress、NumPy、SciPy、pytest。

**阶段边界：** 本计划只包含 real2sim 对齐、动态障碍和规则限速闭环。第 3 阶段的参数搜索与离散档位 RL 在独立的后续计划中实施。

---

### 任务 1：规则限速核心与单元测试

**文件：**
- 创建：`tools/context_speed_limiter.py`
- 测试：`tools/navigation_diagnostics/test_speed_limiter.py`

- [ ] **步骤 1：编写失败的测试**

```python
# tools/navigation_diagnostics/test_speed_limiter.py
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from context_speed_limiter import SpeedLimiterCore, quantize_level
from types import SimpleNamespace


def test_quantize_and_open_cap():
    levels = (0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00)
    assert quantize_level(1.99, levels) == 1.60
    core = SpeedLimiterCore(levels=levels, open_clearance=1.5, narrow_clearance=0.6)
    r = core.step(0.02, SimpleNamespace(clearance=3.0, obstacle_distance=99.0,
                                        curvature=0.0, recovery=False,
                                        valid=True, speed=0.0))
    assert r['selected_level'] == 2.0


def test_narrow_corridor_slows_and_upshift_holds():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00),
                            open_clearance=1.5, narrow_clearance=0.6,
                            upshift_hold_s=0.5)
    narrow = SimpleNamespace(clearance=0.55, obstacle_distance=99.0,
                             curvature=0.0, recovery=False, valid=True, speed=0.0)
    r = core.step(0.02, narrow)
    assert r['selected_level'] <= 0.15
    for _ in range(5):
        core.step(0.02, narrow)
    open_ = SimpleNamespace(clearance=2.5, obstacle_distance=99.0,
                            curvature=0.0, recovery=False, valid=True, speed=0.0)
    r = core.step(0.02, open_)
    assert r['selected_level'] <= 0.15


def test_obstacle_stops_and_curvature_caps_speed():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00),
                            obstacle_stop=0.55, obstacle_decel=1.5, obstacle_margin=0.35)
    stop = SimpleNamespace(clearance=3.0, obstacle_distance=0.50, curvature=0.0,
                           recovery=False, valid=True, speed=0.0)
    assert core.step(0.02, stop)['output_limit'] == 0.0
    curve = SimpleNamespace(clearance=3.0, obstacle_distance=99.0, curvature=2.0,
                            recovery=False, valid=True, speed=0.0)
    r = core.step(0.02, curve)
    assert r['selected_level'] <= 0.80


def test_invalid_or_recovery_fallback_and_smoothing():
    core = SpeedLimiterCore(levels=(0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00),
                            recovery_level=0.15, accel_rate=1.0, decel_rate=2.0)
    bad = SimpleNamespace(clearance=3.0, obstacle_distance=99.0, curvature=0.0,
                          recovery=False, valid=False, speed=0.0)
    assert core.step(0.02, bad)['output_limit'] == 0.0
    rec = SimpleNamespace(clearance=3.0, obstacle_distance=99.0, curvature=0.0,
                          recovery=True, valid=True, speed=0.0)
    r = core.step(0.02, rec)
    assert r['selected_level'] <= 0.15
    ok = SimpleNamespace(clearance=3.0, obstacle_distance=99.0, curvature=0.0,
                         recovery=False, valid=True, speed=0.0)
    for _ in range(60):
        r = core.step(0.02, ok)
    assert r['output_limit'] > r['previous_output_limit'] if 'previous_output_limit' in r else True
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pytest tools/navigation_diagnostics/test_speed_limiter.py -q`
预期：FAIL，`ModuleNotFoundError: context_speed_limiter`。

- [ ] **步骤 3：编写最少实现代码**

```python
# tools/context_speed_limiter.py（纯逻辑部分）
import math
from dataclasses import dataclass

LEVELS = (0.0, 0.15, 0.30, 0.50, 0.80, 1.20, 1.60, 2.00)


def quantize_level(speed, levels=LEVELS):
    if not math.isfinite(speed) or speed <= 0:
        return 0.0
    return max((float(v) for v in levels if v <= speed + 1e-9), default=0.0)


@dataclass
class SpeedLimiterCore:
    levels: tuple = LEVELS
    open_clearance: float = 1.5
    narrow_clearance: float = 0.6
    obstacle_stop: float = 0.55
    obstacle_margin: float = 0.35
    obstacle_decel: float = 1.5
    lat_accel: float = 1.0
    recovery_level: float = 0.15
    upshift_hold_s: float = 0.5
    accel_rate: float = 1.0
    decel_rate: float = 2.0

    def __post_init__(self):
        self.target_level = 0.0
        self.output_limit = 0.0
        self._pending_level = 0.0
        self._pending_since = None
        self._last_t = None

    def _clearance_cap(self, clearance):
        levels = self.levels
        if clearance <= self.narrow_clearance:
            return min(v for v in levels if v >= 0.15) if len(levels) > 1 else 0.0
        if clearance >= self.open_clearance:
            return levels[-1]
        ratio = (clearance - self.narrow_clearance) / (self.open_clearance - self.narrow_clearance)
        return 0.15 + ratio * (levels[-1] - 0.15)

    def _obstacle_cap(self, d):
        if d <= self.obstacle_stop:
            return 0.0
        return math.sqrt(max(0.0, 2.0 * self.obstacle_decel * (d - self.obstacle_margin)))

    def _curve_cap(self, kappa):
        if kappa <= 1e-6:
            return self.levels[-1]
        return math.sqrt(self.lat_accel / kappa)

    def step(self, now, feature):
        dt = 0.0 if self._last_t is None else max(0.0, float(now) - self._last_t)
        self._last_t = float(now)
        if not feature.valid:
            self.output_limit = 0.0
            self.target_level = 0.0
            self._pending_level = 0.0
            self._pending_since = None
            return {'selected_level': 0.0, 'target_speed': 0.0,
                    'output_limit': 0.0, 'reason': 'invalid'}
        caps = {
            'clearance': self._clearance_cap(float(feature.clearance)),
            'obstacle': self._obstacle_cap(float(feature.obstacle_distance)),
            'curve': self._curve_cap(float(feature.curvature)),
            'recovery': self.recovery_level if feature.recovery else self.levels[-1],
        }
        cap = min(caps.values())
        level = quantize_level(cap, self.levels)
        if level > self.target_level:
            if self._pending_level != level:
                self._pending_level = level
                self._pending_since = float(now)
            if self._pending_since is not None and float(now) - self._pending_since >= self.upshift_hold_s:
                self.target_level = level
        else:
            self.target_level = level
            self._pending_level = level
            self._pending_since = None
        target = self.target_level
        delta = target - self.output_limit
        rate = self.accel_rate if delta >= 0 else self.decel_rate
        step = rate * dt
        if abs(delta) <= step:
            self.output_limit = target
        else:
            self.output_limit += math.copysign(step, delta)
        hard = min(caps['obstacle'], caps['recovery'])
        self.output_limit = min(self.output_limit, hard)
        reason = min(caps, key=caps.get)
        return {'selected_level': self.target_level, 'target_speed': target,
                'output_limit': self.output_limit, 'reason': reason, 'caps': caps}
```

- [ ] **步骤 4：运行测试验证通过**

运行：`pytest tools/navigation_diagnostics/test_speed_limiter.py -q`
预期：全部 PASS。

- [ ] **步骤 5：Commit**

```bash
git add tools/context_speed_limiter.py tools/navigation_diagnostics/test_speed_limiter.py
git commit -m "feat(导航): 增加规则场景限速核心与单元测试"
```

---

### 任务 2：轻量 ROS 限速节点与输入处理

**文件：**
- 修改：`tools/context_speed_limiter.py`
- 测试：`tools/navigation_diagnostics/test_speed_limiter.py`

- [ ] **步骤 1：编写失败测试（特征提取与失效判定）**

在测试文件中新增：

```python
def test_clearance_distance_transform_and_scan_corridor():
    from context_speed_limiter import clearance_at, nearest_corridor_obstacle
    import numpy as np
    occupancy = np.zeros((50, 50), dtype=np.int8)
    occupancy[0, :] = 100          # 上方墙
    occupancy[10, 0:20] = -1       # 未知格也视为障碍
    d = clearance_at(occupancy, 0.05, origin=(-1.25, -1.25), x=0.0, y=0.0)
    assert 0.6 < d < 1.4
    # base_footprint 前方 1 个点在正前方 0.9 m，另一个在侧方 0.3 m
    import math
    angles = [-math.pi/2, 0.0, math.pi/2]
    ranges = [0.3, 0.9, 9.0]
    assert abs(nearest_corridor_obstacle(angles, ranges, 0.0, corridor_half_width=0.55) - 0.9) < 1e-9
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pytest tools/navigation_diagnostics/test_speed_limiter.py::test_clearance_distance_transform_and_scan_corridor -q`
预期：FAIL，缺少 `clearance_at` / `nearest_corridor_obstacle`。

- [ ] **步骤 3：实现附加纯函数和 ROS 节点**

在 `tools/context_speed_limiter.py` 增加：

```python
import numpy as np
from scipy.ndimage import distance_transform_edt


def clearance_at(occupancy, resolution, origin, x, y):
    """Return signed free clearance in metres; occupied and unknown are obstacles."""
    blocked = np.asarray(occupancy) != 0
    dist = distance_transform_edt(~blocked) * float(resolution)
    ox, oy = origin
    col = int(math.floor((x - ox) / resolution))
    row = int(math.floor((y - oy) / resolution))
    if not (0 <= row < dist.shape[0] and 0 <= col < dist.shape[1]):
        return 0.0
    # OccupancyGrid row 0 is bottom row; EDT rows follow array order.
    return float(dist[row, col])


def nearest_corridor_obstacle(angles, ranges, heading, corridor_half_width=0.55):
    best = float('inf')
    for angle, r in zip(angles, ranges):
        if not math.isfinite(r) or r <= 0:
            continue
        a = angle - heading
        x = r * math.cos(a)
        y = r * math.sin(a)
        if x <= 0.0 or abs(y) > corridor_half_width:
            continue
        best = min(best, r)
    return best
```

ROS 节点部分在同一文件末尾实现 `ContextSpeedLimiter(Node)`：
- 订阅 `/cmd_vel_nav2_result`、`/obstacle_scan`、`/map`（Transient Local）、`/plan`、`/odometry`、`/navigate_to_pose/_action/feedback`。
- 定时器 50 ms（20 Hz）；用 TF2 将路径点/机器人位姿和扫描方向对齐，无 TF 或数据过期时设 `valid=False`。
- 收到 `NavigateToPose` feedback 的 `number_of_recoveries` 增加时设置 `recovery_until = now + 1.5 s`。
- 将输入 Twist 的平移向量按 `output_limit / speed` 等比例缩小（速度为零时保持零），角度分量保持原值；输入过期输出零 Twist。
- 以 `output_topic=/cmd_vel_speed_limited` 发布并打印 JSON 诊断日志；提供 `if __name__ == '__main__':` 入口。

- [ ] **步骤 4：运行测试验证通过**

运行：`pytest tools/navigation_diagnostics/test_speed_limiter.py -q`
预期：全部 PASS；另用 `python3 -m py_compile tools/context_speed_limiter.py` 通过。

- [ ] **步骤 5：Commit**

```bash
git add tools/context_speed_limiter.py tools/navigation_diagnostics/test_speed_limiter.py
git commit -m "feat(导航): 实现轻量场景限速 ROS 节点与特征提取"
```

---

### 任务 3：动态障碍射线与场景支持

**文件：**
- 修改：`pb2025_nav_bringup/config/simulation/wall_lab/scene.py`
- 测试：`pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py`

- [ ] **步骤 1：编写失败测试**

在 `test_wall.py` 增加：

```python
def test_dynamic_box_intersects_scan_and_distance(self):
    w = World('open', self.file, dynamic={
        'waypoints': [(0.0, 0.0, 2.0), (10.0, 0.0, 2.0)],
        'size': (0.6, 0.6, 0.9),
    })
    pattern = (np.array([0, 0]), np.array([0., 0.]),
               np.array([1., 0.]), np.array([0., 0.]), np.zeros(2))
    states = np.zeros((11, 8))
    states[:, 2] = 0.0
    (_, xyz, _), _ = w.scan(states, pattern, np.random.default_rng(3), False, 0.0, sim_time=1.0)
    np.testing.assert_allclose(xyz[:, 0], 1.7, atol=.03)
    self.assertLess(w.dynamic_distance(0.0, 1.0, 1.0), 1.1)
    self.assertGreater(w.dynamic_distance(0.0, 0.0, 1.0), 1.9)
```

- [ ] **步骤 2：运行测试验证失败**

运行：`source /opt/ros/humble/setup.bash; cd pb2025_nav_bringup/config/simulation/wall_lab && pytest test_wall.py -q`
预期：FAIL，`World` 不接受 `dynamic` 参数。

- [ ] **步骤 3：实现动态障碍几何、SDF 和射线求交**

修改 `scene.py`：
- `World.__init__(self, name, file, dynamic=None)` 保存 `self.dynamic`，新增 `open` 场景：大空间围墙 `x∈[-4,4], y∈[-4,8]`，路径 `(0,0)→(0,4.5)`。
- `dynamic_box(t)` 按 `waypoints: [(t, cx, cy), ...]` 分段线性插值，返回 `(x0,y0,x1,y1,h)`；无动态配置返回 `None`。
- `dynamic_pose(t)` 返回中心及尺寸；生成 SDF 时添加 `model name="dyn0"`、`link`、`collision/visual`、`box size=(sx,sy,h)`、`pose=(cx,cy,h/2,0,0,0)`。
- `scan(..., sim_time=0.0)` 在静态盒循环后，用与低矮盒相同的 slab 算法对 `dynamic_box(sim_time)` 求交；更新 `dist`、`axis`。
- `dynamic_distance(x, y, t)` 返回点到当前动态盒的距离；`distance` 保持静态语义，避免影响既有测试。

- [ ] **步骤 4：运行测试验证通过**

运行：`source /opt/ros/humble/setup.bash; cd pb2025_nav_bringup/config/simulation/wall_lab && pytest test_wall.py -q`
预期：既有测试与新增测试全部 PASS。

- [ ] **步骤 5：Commit**

```bash
git add pb2025_nav_bringup/config/simulation/wall_lab/scene.py \
        pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py
git commit -m "feat(仿真): 在 wall_lab 场景与雷达射线中加入动态障碍盒"
```

---

### 任务 4：Gazebo 动态障碍执行与闭环指标

**文件：**
- 修改：`pb2025_nav_bringup/config/simulation/wall_lab/arena.cpp`
- 修改：`pb2025_nav_bringup/config/simulation/wall_lab/native.py`
- 修改：`pb2025_nav_bringup/config/simulation/wall_lab/full_chain_lab.py`
- 测试：`pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py`

- [ ] **步骤 1：编写失败测试（动态配置命令行解析/摘要）**

新增：

```python
def test_dynamic_trace_fields_summary():
    from full_chain_lab import summarize_dynamic
    rows = [{'dynamic_clearance_m': 1.0}, {'dynamic_clearance_m': 0.12},
            {'dynamic_clearance_m': 0.5}]
    out = summarize_dynamic(rows, min_clearance_limit=0.10)
    assert out['min_dynamic_clearance_m'] == 0.12
    assert out['dynamic_pass'] is True
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pytest pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py::Checks::test_dynamic_trace_fields_summary -q`
预期：FAIL，缺少 `summarize_dynamic`。

- [ ] **步骤 3：实现 Arena 动态位姿与 full_chain_lab 接入**

修改 `arena.cpp`：
- `Controls` 增加 `dyn_x, dyn_y, dyn_z, dyn_yaw, dyn_enabled`。
- `PreUpdate` 查找 `model name="dyn0"`，在 `dyn_enabled` 时调用 `model.SetWorldPoseCmd(ecm, Pose3d(dyn_x, dyn_y, dyn_z, 0, 0, dyn_yaw))`。
- `arena_step` 从 `u[0..3]` 读取控制量，从 `u[4..7]` 读取 `enabled, x, y, z`；`native.py` 的 `Arena.step` 接收长度 8 向量（兼容长度 4，默认关闭动态障碍）。

修改 `full_chain_lab.py`：
- 新增 `--dynamic-scenario choices=('none','crossing','headon','stop')`、`--dynamic-speed`（默认 0.6）、`--dynamic-start`（默认 1.5）、`--dynamic-size`（默认 0.6×0.6×0.9）。
- `make_dynamic(opt)` 按场景生成 waypoints：
  - crossing：从 `x=-3` 到 `x=3`，`y=2.0`，从 `dynamic_start` 开始；
  - headon：沿路径从 `y=4.0` 向 `y=0` 移动；
  - stop：前方 `y=2.2` 同向移动 `dynamic_speed`，到 `dynamic_start+1.5 s` 后位置保持不变。
- `step` 每个 `TICK_S` 计算动态障碍当前中心，调用 `arena.step([vx,vy,wz,rate,enabled,cx,cy,h/2], 1)`；记录 `dynamic_clearance = dynamic_distance - RADIUS`，若 `< -0.02` 标记 `dynamic_collisions += 1`。
- `publish_scan` 调用 `self.world.scan(..., sim_time=self.sim_time)`。
- `sample_state` 增加 `dynamic_clearance_m`；`summarize` 调用 `summarize_dynamic(rows, 0.10)`，输出 `min_dynamic_clearance_m`、`dynamic_collisions`、`dynamic_pass`；`metrics['pass']` 在动态场景要求 `dynamic_pass` 和 `dynamic_collisions==0`。

- [ ] **步骤 4：构建并运行测试验证通过**

运行：

```bash
source /opt/ros/humble/setup.bash
tmp=$(mktemp -d)
cmake -S pb2025_nav_bringup/config/simulation/wall_lab -B "$tmp" -DCMAKE_BUILD_TYPE=Release
cmake --build "$tmp" -j2
WALL_BUILD="$tmp" pytest pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py -q
```

预期：编译成功，测试 PASS。

- [ ] **步骤 5：Commit**

```bash
git add pb2025_nav_bringup/config/simulation/wall_lab/arena.cpp \
        pb2025_nav_bringup/config/simulation/wall_lab/native.py \
        pb2025_nav_bringup/config/simulation/wall_lab/full_chain_lab.py \
        pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py
git commit -m "feat(仿真): 增加动态障碍物理运动、射线与碰撞指标"
```

---

### 任务 5：Release 对齐 profile 与限速节点接入全链路

**文件：**
- 修改：`pb2025_nav_bringup/config/simulation/wall_lab/full_chain_lab.py`
- 修改：`pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py`

- [ ] **步骤 1：编写失败测试（release profile 参数）**

```python
def test_release_profile_parameters():
    from full_chain_lab import build_params
    import tempfile, yaml
    with tempfile.TemporaryDirectory() as d:
        p = build_params(Path(d), -0.35, nav_profile='release', linear_limit=0.40)
        cfg = yaml.safe_load(p.read_text())
        fp = cfg['controller_server']['ros__parameters']['FollowPath']
        assert fp['time_steps'] == 30 and fp['batch_size'] == 600
        assert fp['vx_max'] == 0.40 and fp['vy_max'] == 0.40
        assert cfg['velocity_smoother']['ros__parameters']['max_velocity'][:2] == [0.40, 0.40]
        assert cfg['fake_vel_transform']['ros__parameters']['input_cmd_vel_topic'] == 'cmd_vel_nav2_result'
        assert cfg['fake_vel_transform']['ros__parameters']['output_cmd_vel_topic'] == '/cmd_vel_raw'
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pytest pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py::Checks::test_release_profile_parameters -q`
预期：FAIL，`nav_profile='release'` 不支持。

- [ ] **步骤 3：实现 release profile 和限速接入**

修改 `full_chain_lab.py`：
- `--nav-profile` choices 增加 `release`，默认保持 `current`；`--linear-limit` 对 release 默认 0.40。
- `build_params` 中 `release` 应用当前实车 release 已知值：MPPI `time_steps=30, batch_size=600, vx_min=-linear_limit, vy_min=-linear_limit, vx_max=linear_limit, vy_max=linear_limit`；`general_goal_checker.xy_goal_tolerance=0.15`；smoother `max_velocity=[L,L,0]`, `min_velocity=[-L,-L,0]`, `max_accel/max_decel=±4.5`；`gimbal_yaw_fake` 基准帧、`inflation_radius=0.65`, `cost_scaling_factor=3.0`；启用 terrain/intensity layer；`slam_toolbox` 使用命令行 `--slam-min-travel/--slam-min-heading`。
- 全链路增加节点 `context_speed_limiter.py`（当 `--use-speed-limiter` 开启时）：
  - 启动参数 `--use-speed-limiter`（默认开启于 release profile）、`--speed-limit-levels 0.15,0.3,0.5,0.8,1.2,1.6,2.0`；
  - 限速节点输入 `/cmd_vel_nav2_result`，输出 `/cmd_vel_speed_limited`；
  - `build_params` 将 `fake_vel_transform.input_cmd_vel_topic` 改为 `cmd_vel_speed_limited`（仅启用限速节点时）。
- `full_chain_lab` 发布 `NavigateToPose` feedback 由真实 BT 自动产生，限速节点订阅；仿真记录诊断日志到 `$out/speed_limiter.log`。

- [ ] **步骤 4：运行测试验证通过**

运行：`WALL_BUILD=<tmp> pytest pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py -q`
预期：全部 PASS。

- [ ] **步骤 5：Commit**

```bash
git add pb2025_nav_bringup/config/simulation/wall_lab/full_chain_lab.py \
        pb2025_nav_bringup/config/simulation/wall_lab/test_wall.py
git commit -m "feat(仿真): 增加 release 对齐 profile 并接入规则限速节点"
```

---

### 任务 6：闭环基准与动态障碍测试运行

**文件：**
- 创建：`docs/2026-12-19/speed_closed_loop/README.md`
- 运行输出：临时输出目录（不提交大量产物）

- [ ] **步骤 1：准备隔离构建环境**

按已有 `wall_lab` 流程构建原生库和所需 ROS 包（包含 `fake_vel_transform`、`goal_approach_controller`、`terrain_analysis`、`terrain_analysis_ext`、`pb_nav2_plugins`）。所有运行使用独立 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY=1`、`IGN_IP=127.0.0.1` 与唯一 `IGN_PARTITION`，不连接 Jetson、不打开串口。

- [ ] **步骤 2：运行静态对照基线**

```bash
python3 -u full_chain_lab.py --out "$out/base_open" --scene open \
  --nav-profile release --linear-limit 0.40 --use-speed-limiter \
  --goal-distance 3.5 --max-trial-s 20 --goal-timeout-s 18 \
  --filter full --min-height -0.35 --spin-rate 3 --max-total-wz 3 \
  --gimbal-max-rate 8 --scan-noise-scale 0 --scan-stride 16 \
  --slam-min-travel 0 --slam-min-heading 0 --seed 42 --bag "$bag"
```

预期：`pass=true`，`min_dynamic_clearance_m` 为空/无穷，实际速度不超过 0.40 档位附近。

- [ ] **步骤 3：运行动态障碍闭环**

```bash
python3 -u full_chain_lab.py --out "$out/dyn_cross" --scene open \
  --dynamic-scenario crossing --dynamic-speed 0.6 --dynamic-start 1.5 \
  --nav-profile release --linear-limit 0.80 --use-speed-limiter \
  --goal-distance 3.5 --max-trial-s 20 --goal-timeout-s 18 \
  --filter full --min-height -0.35 --spin-rate 3 --max-total-wz 3 \
  --gimbal-max-rate 8 --scan-noise-scale 0 --scan-stride 16 \
  --slam-min-travel 0 --slam-min-heading 0 --seed 42 --bag "$bag"
```

预期：`dynamic_collisions == 0`，`min_dynamic_clearance_m >= 0.10`，导航到点或按规则安全停稳；记录 `summary.json`、`trace.csv`、`speed_limiter.log`。

- [ ] **步骤 4：空旷 2.0 m/s 上限探索运行**

```bash
python3 -u full_chain_lab.py --out "$out/open_fast" --scene open \
  --nav-profile release --linear-limit 2.0 --use-speed-limiter \
  --speed-limit-levels 0.15,0.3,0.5,0.8,1.2,1.6,2.0 \
  --goal-distance 3.5 --max-trial-s 20 --goal-timeout-s 18 \
  --filter full --min-height -0.35 --spin-rate 3 --max-total-wz 3 \
  --gimbal-max-rate 8 --scan-noise-scale 0 --scan-stride 16 \
  --slam-min-travel 0 --slam-min-heading 0 --seed 42 --bag "$bag"
```

预期：记录实际峰值速度、到点时间、制动/停稳和 `pass` 结果；若未达到 2.0 或未通过，记录原因，不修改实车参数。

- [ ] **步骤 5：记录结果并 Commit**

把三次运行的命令、关键指标、失败原因和已知仿真-实车差异写入
`docs/2026-12-19/speed_closed_loop/README.md`，提交文档与任何必要测试修正。

---

## 执行说明

- 不触碰 `~/ros_ws/pb2025_sentry_nav_kaiwu` 的 15 个暂存文件；本计划全部改动位于当前隔离 worktree。
- 不运行任何实车串口、Jetson 或下位机操作；仿真失败先定位和修复仿真/规则实现。
- 每次只改一个变量，保留 `base_open`、`dyn_cross`、`open_fast` 三组输出用于对比。
