"""Run three scenarios per case. Use a different local DDS domain per worker."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
from pathlib import Path
import subprocess
import sys

from disturbance import cases, SCENES


def summary(out):
    rows = []
    for path in sorted(out.glob('*/metrics.json')):
        run = json.loads(path.read_text())
        for leg in run['results']:
            rows.append(dict(world_hold=run.get('world_hold', False), case=run['case'], scene=run['scene'], seed=run['seed'],
                             **run['levels'], **leg))
    if rows:
        with (out/'legs.csv').open('w') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)


def launch(job):
    index, out, name, scene, seed, hold = job
    dest = out/(name+'-'+scene)
    if dest.exists():
        raise FileExistsError(dest)
    for attempt in range(2):
        code = execute(dest, name, scene, seed, index, hold)
        if (dest/'metrics.json').exists() or attempt or any(dest.glob('leg*.csv')):
            break
        log = dest.with_suffix('.log')
        if 'inactive navigation graph' not in log.read_text():
            break
        print(name, scene, 'retrying initial activation before any goal', flush=True)
        dest.rename(out/(dest.name+'.boot-failure'))
        log.rename(out/(dest.name+'.boot-failure.log'))
    if not (dest/'metrics.json').exists() or code not in (0, 1):
        raise RuntimeError(f'graph failure, inspect {dest}.log')
    result = json.loads((dest/'metrics.json').read_text())['results']
    print(name, scene, len(result), result[-1]['failures'] or 'pass', flush=True)
    return code


def execute(dest, name, scene, seed, index, hold):
    with dest.with_suffix('.log').open('x') as log:
        proc = subprocess.run([sys.executable, Path(__file__).with_name('stress.py'), dest,
                               '--scene', scene, '--case', name, '--seed', str(seed),
                               '--domain', str(188+index)] + (['--world-hold'] if hold else []),
                              stdout=log, stderr=subprocess.STDOUT)
    return proc.returncode


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--seed', type=int, default=20261213)
    ap.add_argument('--world-hold', action='store_true')
    ap.add_argument('--cases', nargs='+', choices=cases(), default=list(cases()))
    args = ap.parse_args()
    args.out.mkdir(exist_ok=True)
    failed = 0
    jobs = [(name, scene) for name in args.cases for scene in SCENES]
    # Separate baseline, all single faults and incremental combinations.
    with ThreadPoolExecutor(max_workers=6) as pool:
        for stage in (['base'], list(cases())[1:7], list(cases())[7:]):
            batch = [job for job in jobs if job[0] in stage]
            for i in range(0, len(batch), 6):
                failed += sum(pool.map(launch, [(idx,args.out,name,scene,args.seed,args.world_hold)
                                  for idx,(name,scene) in enumerate(batch[i:i+6])]))
                summary(args.out)
    print('failed scenarios', failed, 'of', len(jobs))
    sys.exit(int(failed>0))
