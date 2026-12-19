from pathlib import Path
import subprocess
import yaml

ROOT = Path(__file__).resolve().parents[2]
BRINGUP = ROOT / 'pb2025_nav_bringup'


def test_slam_does_not_override_point_lio_recording():
    params = yaml.safe_load((BRINGUP / 'config/reality/nav2_params.yaml').read_text())
    assert not params['point_lio']['ros__parameters']['pcd_save']['pcd_save_en']
    assert 'pcd_save.pcd_save_en' not in (BRINGUP / 'launch/slam_launch.py').read_text()


def test_entry_has_no_automatic_motion_or_conflicting_tf():
    start = ROOT / 'tools/start_nav.sh'
    subprocess.run(['bash', '-n', str(start)], check=True)
    script = start.read_text()
    for bad in ('mode spin', 'enabled:=true', 'static_transform_publisher', 'pgrep '):
        assert bad not in script
    assert 'use_gimbal_manager:=False' in script
    assert 'use_joy_teleop:=False' in script
    assert 'mode:=none' in script


def test_missing_release_fails_before_start(tmp_path):
    from shutil import copy
    entry = tmp_path / 'start_nav.sh'
    copy(ROOT / 'tools/start_nav.sh', entry)
    result = subprocess.run(['bash', str(entry), 'check'], env={'HOME': str(tmp_path)},
                            timeout=5, capture_output=True, text=True)
    assert result.returncode != 0
    assert 'nav_env.sh' in result.stderr


def test_launcher_helpers_available():
    for script in ('nav_env.sh', 'start_nav.sh'):
        subprocess.run(['bash', '-n', str(ROOT / 'tools' / script)], check=True)
    for name in ('nav_preflight.py', 'nav_health.py'):
        path = Path(__file__).with_name(name)
        assert path.is_file()
        compile(path.read_bytes(), name, 'exec')


def test_health_window_requires_recent_independent_observations():
    from nav_health import Window

    window = Window()
    for i in range(25):
        window.add(10., 10.02)
    assert not window.ready(10.02)
    for i in range(21):
        t = 11. + i*.05
        window.add(t, t+.02)
    assert window.ready(12.03)
    assert not window.ready(12.2)
    window.add(12.05, 12.31)
    assert not window.ready(12.31)


def test_no_command_publisher_before_startup():
    from nav_health import owners_ok

    assert owners_ok([], startup=True)
    assert not owners_ok(['other'], startup=True)
    assert owners_ok(['chassis_drive'], startup=False)
    assert not owners_ok(['chassis_drive', 'chassis_drive'], startup=False)


def test_preflight_rejects_wrong_scan_and_boot_spin():
    import pytest
    from nav_preflight import validate_pipeline

    params = BRINGUP / 'config/reality'
    config = yaml.safe_load((params / 'nav2_params.yaml').read_text())
    overrides = yaml.safe_load((params / 'mppi_chassis.yaml').read_text())
    for key, values in overrides.items():
        config[key]['ros__parameters'].update(values['ros__parameters'])
    validate_pipeline(config)
    for node, name, wrong in [('fake_vel_transform', 'init_spin_speed', 3.),
                              ('slam_toolbox', 'scan_topic', 'wrong'),
                              ('pointcloud_to_laserscan', 'min_height', .25)]:
        values = config[node]['ros__parameters']
        previous, values[name] = values[name], wrong
        with pytest.raises(RuntimeError):
            validate_pipeline(config)
        values[name] = previous


def test_process_state_tolerates_nul_padding_and_partial_lines(monkeypatch, tmp_path):
    from nav_processes import roots

    state = tmp_path / 'pids'
    state.write_bytes(b'driver 1 2\n\x00\x00\x00\nbroken\nfilter 3 4\n')
    import nav_processes
    monkeypatch.setattr(nav_processes, 'PIDS', state)
    assert roots() == {1: ('driver', 2), 3: ('filter', 4)}
