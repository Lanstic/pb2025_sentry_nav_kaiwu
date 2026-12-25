from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
SPIN = ROOT / 'tools/nav_spin_request.py'
START = ROOT / 'tools/start_nav.sh'


def test_spin_request_script_has_cli():
    result = subprocess.run(
        [sys.executable, str(SPIN), '--help'],
        capture_output=True, text=True, timeout=5)
    assert result.returncode == 0
    assert '--rate-hz' in result.stdout
    assert '--mode-topic' in result.stdout
    assert '--override-timeout' in result.stdout


def test_start_nav_wires_observer_and_small_spin():
    script = START.read_text()
    assert 'chassis_observer.py' in script
    assert 'nav_spin_request.py' in script
    assert '--mode 2' in script
    assert 'mode:=none' in script
    assert 'no boot-time spin' not in script
    subprocess.run(['bash', '-n', str(START)], check=True)
    compile(SPIN.read_bytes(), str(SPIN), 'exec')
