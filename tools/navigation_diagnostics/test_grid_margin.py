"""Offline tests. No ROS graph or hardware is needed."""
from array import array
from dataclasses import dataclass, field
import math
from types import SimpleNamespace

import numpy as np
import pytest

from grid_margin import pad_grid


@dataclass
class Grid:
    header: str = 'map'
    info: object = None
    data: array = field(default_factory=lambda: array('b', [-1, 0, 10, 100, 0, 1]))


def fixture_grid(yaw):
    rotation = SimpleNamespace(x=0., y=0., z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    origin = SimpleNamespace(position=SimpleNamespace(x=2., y=-3.), orientation=rotation)
    return Grid(info=SimpleNamespace(width=3, height=2, resolution=.05, origin=origin))


@pytest.mark.parametrize('yaw', [0, math.pi / 2, -.21])
@pytest.mark.parametrize('margin,cells', [(1., 20), (.11, 3)])
def test_unknown_border_and_pose(yaw, margin, cells):
    src = fixture_grid(yaw)
    out = pad_grid(src, margin)
    expected = np.full((2 + 2 * cells, 3 + 2 * cells), -1, dtype=np.int8)
    expected[cells:-cells, cells:-cells] = np.asarray(src.data).reshape(2, 3)
    assert out.header == src.header
    assert (out.info.height, out.info.width) == expected.shape
    np.testing.assert_array_equal(np.asarray(out.data), expected.ravel())
    p = out.info.origin.position
    distance = cells * src.info.resolution
    assert p.x + distance * (math.cos(yaw) - math.sin(yaw)) == pytest.approx(2.)
    assert p.y + distance * (math.cos(yaw) + math.sin(yaw)) == pytest.approx(-3.)
    assert src == fixture_grid(yaw)
    assert pad_grid(src, 0) == src


def test_invalid_input():
    grid = fixture_grid(0)
    with pytest.raises(ValueError):
        pad_grid(grid, -1)
    grid.info.width = 4
    with pytest.raises(ValueError):
        pad_grid(grid)
    grid.info.resolution = 0
    with pytest.raises(ValueError):
        pad_grid(grid)


def test_static_snapshot_boundary():
    src = fixture_grid(0.)
    info = src.info
    info.width, info.height = 199, 73
    info.resolution = float(np.float32(.05))
    info.origin.position.x, info.origin.position.y = -3.5494883463, -.0019747846
    src.data = array('b', [-1]) * (199 * 73)
    src.data[71:74] = array('b', [0, 100, -1])
    y = -.0038757074
    assert math.floor((y-info.origin.position.y)/info.resolution) == -1
    padded = pad_grid(src)
    assert y - padded.info.origin.position.y - .4 > .59
    assert (padded.info.width, padded.info.height) == (239, 113)
    assert padded.data[20*239+91:20*239+94] == array('b', [0, 100, -1])
    assert padded.data[19*239+91] == -1


@pytest.mark.parametrize('profile,slam,enabled', [
    ('chassis', 'True', True), ('chassis', 'False', False), ('trial', 'true', False)])
def test_only_chassis_slam_routes_global_layer(profile, slam, enabled):
    from pathlib import Path
    import runpy
    import yaml
    from launch import LaunchContext
    from launch_ros.actions import Node

    root = Path(__file__).resolve().parents[2] / 'pb2025_nav_bringup'
    params = root / 'config/reality'
    select = runpy.run_path(str(root / 'launch/rm_navigation_reality_launch.py'))['select_mppi_params']
    ctx = LaunchContext()
    ctx.launch_configurations.update(mppi_profile=profile, slam=slam, namespace='demo',
                                     params_file=str(params / 'nav2_params.yaml'))
    actions = select(ctx, params)
    for action in actions:
        if not isinstance(action, Node):
            action.execute(ctx)
    config = yaml.safe_load(Path(ctx.launch_configurations['params_file']).read_text())
    global_params = config['global_costmap']['global_costmap']['ros__parameters']
    local_params = config['local_costmap']['local_costmap']['ros__parameters']
    assert 'map_topic' not in local_params['static_layer']
    topic = global_params['static_layer'].get('map_topic')
    assert topic == ('<robot_namespace>/global_grid_input' if enabled else None)
    if enabled:
        assert global_params['track_unknown_space']
        assert config['planner_server']['ros__parameters']['GridBased']['allow_unknown'] is False
        assert sum(isinstance(a, Node) for a in actions) == 2
        for axis, size in [('x', 'width'), ('y', 'height')]:
            assert global_params['origin_'+axis] == -global_params[size]/2
            assert global_params[size] >= 2.
