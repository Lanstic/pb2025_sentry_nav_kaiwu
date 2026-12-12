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
