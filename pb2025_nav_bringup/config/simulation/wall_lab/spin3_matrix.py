"""Run the 3 rad/s gimbal-independent MPPI matrix in separate Gazebo processes."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import uuid

import numpy as np

SCENES = ('parallel', 'inner', 'outer', 'obstacle')
BASEFLAGS = '--spin-rate 3 --gimbal-gain 7 --gimbal-max-rate 8'
VARIANTS = {
    'off': '--profile off',
    'base': '',
    'fix': '--predict',
    'sync': '--predict --discrete',
    'smooth': '--predict --discrete --alpha .3',
    'curve': '--predict --discrete --alpha .3 --profile curve',
    'live': '--live-joint',
    'livef': '--live-joint --alpha .3',
    'livec': '--live-joint --alpha .3 --profile curve',
}


def evaluate(folder):
    stats = json.loads((folder/'summary.json').read_text())
    t = np.genfromtxt(folder/'trace.csv', names=True, delimiter=',')
    moving = np.hypot(t['vx'], t['vy']) >= .10
    delta = np.diff(np.unwrap(np.arctan2(t['vy'], t['vx'])))
    jumps = np.degrees(abs(delta[moving[1:] & moving[:-1]]))
    stats['turn95_deg_per_50ms'] = float(np.percentile(jumps, 95)) if jumps.size else None
    cross_limit = 1.0 if stats['scene'] == 'obstacle' else .15
    spin_ok = True if stats['profile'] == 'off' else abs(stats['wz_max'] - 3.) <= .05
    stats['pass'] = bool(
        stats['settled'] and stats['goal_m'] <= .035 and stats['gap_m'] >= .10 and
        stats['cross95_m'] <= cross_limit and stats['speed_max'] <= .30001 and
        stats['wz_error_max'] <= .05 and spin_ok and
        stats['axis95_deg'] <= 5 and stats['velocity95_deg'] is not None and
        stats['velocity95_deg'] <= 5 and stats['turn95_deg_per_50ms'] is not None and
        stats['turn95_deg_per_50ms'] <= 5)
    return {'case': folder.name, **stats}


def matrix(root, domain):
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', IGN_IP='127.0.0.1',
               ROS_DOMAIN_ID=str(domain), OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
               PYTHONDONTWRITEBYTECODE='1')
    for key in ('ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE'):
        env.pop(key, None)
    env['IGN_GAZEBO_SYSTEM_PLUGIN_PATH'] = env['WALL_BUILD']
    root.mkdir(parents=True, exist_ok=False)
    env['ROS_LOG_DIR'] = str(root/'log')
    cases = [(tag+'_'+scene, scene, (BASEFLAGS+' '+flags).strip())
             for tag, flags in VARIANTS.items() for scene in SCENES]
    rows = []
    for name, scene, flags in cases:
        env['IGN_PARTITION'] = 'wall3_'+uuid.uuid4().hex
        with (root/(name+'.log')).open('w') as log:
            subprocess.run([sys.executable, Path(__file__).with_name('spin_nav.py'),
                            scene, root/name, *flags.split()], check=True, env=env,
                           stdout=log, stderr=subprocess.STDOUT)
        rows.append(evaluate(root/name))
    with (root/'metrics.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    finals = [r for r in rows if r['case'].startswith(('livef', 'livec', 'smooth', 'curve'))]
    print(len(rows), 'runs, final variants passed', sum(bool(r['pass']) for r in finals),
          'of', len(finals))
    return all(r['pass'] for r in finals)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--domain', type=int, default=182)
    opts = parser.parse_args()
    sys.exit(0 if matrix(opts.root.resolve(), opts.domain) else 1)
