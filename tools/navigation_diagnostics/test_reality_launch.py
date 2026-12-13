"""Exercise launch defaults without starting drivers or opening devices."""
from pathlib import Path
import runpy

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest


def entry():
    root = Path(__file__).resolve().parents[2] / 'pb2025_nav_bringup'
    launch = runpy.run_path(str(root / 'launch/rm_navigation_reality_launch.py'))
    launch['generate_launch_description'].__globals__['get_package_share_directory'] = lambda _: str(root)
    return launch


@pytest.mark.parametrize('profile,slam,mppi,explicit,expected', [
    ('chassis', 'True', 'true', None, 'False'),
    ('chassis', 'True', 'true', 'True', 'True'),
    ('chassis', 'False', 'True', None, 'True'),
    ('trial', 'True', 'True', None, 'True'),
    ('chassis', 'True', 'False', None, 'True'),
])
def test_container_default(profile, slam, mppi, explicit, expected):
    ctx = LaunchContext()
    ctx.launch_configurations.update(mppi_profile=profile, slam=slam, use_mppi=mppi)
    if explicit:
        ctx.launch_configurations['use_composition'] = explicit
    for action in entry()['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    assert ctx.launch_configurations['use_composition'] == expected


def test_sdk_override_scoped_and_missing_path_fails(monkeypatch, tmp_path):
    env = entry()['livox_environment']
    monkeypatch.delenv('LIVOX_ISOLATED_LIB_DIR', raising=False)
    assert env() == {}
    monkeypatch.setenv('LIVOX_ISOLATED_LIB_DIR', str(tmp_path))
    with pytest.raises(FileNotFoundError):
        env()
    (tmp_path / 'liblivox_lidar_sdk_shared.so').touch()
    monkeypatch.setenv('LD_LIBRARY_PATH', '/usr/local/lib')
    assert env() == {'LD_LIBRARY_PATH': str(tmp_path) + ':/usr/local/lib'}
    import os
    assert os.environ['LD_LIBRARY_PATH'] == '/usr/local/lib'
