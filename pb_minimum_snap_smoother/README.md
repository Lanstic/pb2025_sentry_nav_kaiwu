# pb_minimum_snap_smoother

Optional Nav2 `nav2_core::Smoother` plugin wrapping the MinimumSnap + SFC
backend from [tdt-nav-kit](https://github.com/T-DT-Algorithm-2026/tdt-nav-kit)
(MIT, vendored under `vendor/tdt_nav_kit/`).

The plugin is opt-in: it is not in `smoother_plugins` by default and the
default behavior tree does not run `SmoothPath`.

## Dependencies and build

Required: ROS 2 Humble Nav2 development packages, Eigen3, OSQP
(`find_package(osqp)`) and OsqpEigen (`find_package(OsqpEigen)`). OpenCV is
not required by this package because the vendored SFC header drops the
optional `cv::Mat` API.

```bash
colcon build --packages-select pb_minimum_snap_smoother \
  --cmake-args -DCMAKE_PREFIX_PATH=/path/to/osqp-eigen/install
```

The vendored `sfcSquare.cpp` fixes the upstream origin sign inconsistency
(`(x - origin)/res` for both lookup and world->cell conversion), so normal
Nav2 map origins can be used.

## Enable

1. Add `minimum_snap_smoother` to `smoother_server.smoother_plugins`.
2. Use the smoothing behavior tree, for example:
   `navigate_to_pose_w_replanning_and_smoothing.xml` (select it via
   `bt_navigator.default_nav_to_pose_bt_xml`).

Parameters are under `smoother_server.minimum_snap_smoother` in
`nav2_params.yaml`. The plugin smooths the global path with MinimumSnap,
using costmap cells above `obstacle_cost_threshold` as hard obstacles, and
falls back to the original path if the solve fails or the endpoint moves.

## Simulation toggle

`wall_lab/full_chain_lab.py` supports `WALL_SMOOTHER=minimum_snap` for the
closed-loop experiment (it starts `smoother_server`, selects this plugin and
the smoothing BT).
