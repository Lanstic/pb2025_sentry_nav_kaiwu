"""Export per-leg measurements and per-scenario outcomes from stress.py archives."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np

from score import report


def export(source, target, groups=('final', 'check5', 'check130', 'hold')):
    legs, scenes = [], []
    target.mkdir(parents=True, exist_ok=True)
    for group in groups:
        for path in sorted((source/group).glob('*/metrics.json')):
            run = json.loads(path.read_text())
            settings = dict(group=group, case=run['case'], scene=run['scene'],
                            tolerance=run['active']['controller_server.general_goal_checker.xy_goal_tolerance'],
                            world_hold=run['world_hold'], seed=run['seed'], **run['levels'])
            results = run['results']
            for leg in results:
                index = leg['leg']
                trace = path.parent/f'leg{index}.csv'
                plan_file = path.parent/f'plan{index}.csv'
                plan = np.loadtxt(plan_file, delimiter=',') if plan_file.exists() else None
                with trace.open() as handle:
                    raw = [{k: float(v) if v else None for k, v in row.items()}
                           for row in csv.DictReader(handle)]
                replay = report(raw, np.array(leg['goal']), plan, leg['recoveries'],
                                leg['start_latency_s'])
                for key, value in replay.items():
                    if isinstance(value, float):
                        matches = np.isclose(value, leg[key], rtol=1e-9, atol=1e-12)
                    else:
                        matches = value == leg[key]
                    if not matches:
                        raise ValueError(f'Inconsistent {key} in {trace}')
                t = np.genfromtxt(trace, delimiter=',', names=True)
                net = np.hypot(t['x'][-1]-t['x'][0], t['y'][-1]-t['y'][0])
                angle = np.arctan2(t['cmd_y'], t['cmd_x'])-np.arctan2(t['raw_y'], t['raw_x'])
                moving = (t['raw']>.1) & (t['cmd']>.05)
                angle_deg = np.degrees(np.abs(np.angle(np.exp(1j*angle[moving]))))
                err = np.abs(np.angle(np.exp(1j*(angle+t['yaw'])[moving])))
                assert np.isclose(t['v'].max(), leg['v_max'])
                assert np.isclose(t['w'].max(), leg['w_max'])
                assert int(t['status'][-1]) == leg['status']
                assert np.isclose(t['gap'].min(), leg['clearance_m'])
                assert np.isclose(t['error'][-1], leg['final_m'])
                if leg['passed']:
                    assert leg['outcome']=='returned' and leg['valid_gate'] and not leg['stale']
                    assert leg['result_m']<=.10 and leg['final_m']<=.075 and leg['clearance_m']>0
                legs.append(dict(**settings, **leg, length_over_net=leg['distance_m']/max(net,1e-9),
                                 relay_delta_deg=np.median(angle_deg) if len(angle_deg) else None,
                                 delta_plus_yaw_deg=np.degrees(np.median(err)) if len(err) else None))
            passed = sum(r['passed'] for r in results)
            scenes.append(dict(**settings, goals=len(run['goals']), attempted=len(results),
                               passed_legs=passed, passed=passed==len(run['goals']),
                               last_outcome=results[-1]['outcome'], failures=results[-1]['failures'],
                               v_max=max(r['v_max'] for r in results),
                               w_max=max(r['w_max'] for r in results),
                               clearance_m=min(r['clearance_m'] for r in results)))
    for name, rows in [('legs', legs), ('scenarios', scenes)]:
        with (target/(name+'.csv')).open('w') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator='\n')
            writer.writeheader()
            for row in rows:
                writer.writerow({k: round(v, 7) if isinstance(v, float) else v
                                 for k, v in row.items()})
    return scenes, legs


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('source', type=Path)
    ap.add_argument('target', type=Path)
    ap.add_argument('--groups', nargs='+', default=['final', 'check5', 'check130', 'hold'])
    args = ap.parse_args()
    scenes, legs = export(args.source, args.target, args.groups)
    print(len(scenes), 'scenarios,', len(legs), 'legs')
