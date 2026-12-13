"""Export small, reviewable results without any live ROS graph."""
import csv
import gzip
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

root, out = map(Path, sys.argv[1:])
out.mkdir(exist_ok=True, parents=True)
rows = []
for f in sorted(root.glob('*-*/summary.json')):
    name = f.parent.name
    case, mode, seed = name.split('-')
    r = json.loads(f.read_text())
    if 'finished cleanly' not in (root/(name+'.log')).read_text():
        raise RuntimeError(f'Launch did not exit cleanly: {name}')
    tr = np.genfromtxt(f.parent/'trace.csv', delimiter=',', names=True)
    assert len(tr) == r['frames'] and np.allclose(np.diff(tr['t']), .05)
    assert np.isfinite(tr.view(float)).all()
    assert abs(max(tr['raw_err'])-r['raw_max']) < .00001
    assert np.min(tr['global_margin']) > 0
    r.setdefault('fix_times', [])
    r['duration'] = round(r['duration'], 3)
    r['settled'] = (r['remaining'] <= .15 and abs(r['end_spin']) < .05 and r['end_speed'] < .03)
    r['localization'] = (r['max_gap_ms'] <= 125 and not r['lost'] and r['pos95'] <= .05
                         and r['posmax'] <= .10 and r['jump'] <= .05 and not r['held_end'])
    r['route'] = (r['localization'] and r['settled'] and r['wall'] >= .10 and r['edge'] > 0
                  and r['aim95'] <= 6. and r['fast_s'] >= 2 and not r['halted_at']
                  and (case != 'spin' or r['spin_fast_s'] >= 2))
    rows.append(dict(case=case, mode=mode, seed=seed, **r))

with (out/'runs.csv').open('w') as f:
    writer = csv.DictWriter(f, fieldnames=rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)
with gzip.open(out/'traces.csv.gz', 'wt', compresslevel=7) as f:
    for i, d in enumerate(rows):
        name = '{case}-{mode}-{seed}'.format(**d)
        lines = (root/name/'trace.csv').read_text().splitlines()
        if i == 0:
            f.write('run,'+lines[0]+'\n')
        for line in lines[1:]:
            f.write(name+','+line+'\n')


def trace(name):
    return np.genfromtxt(root/(name+'-42')/'trace.csv', delimiter=',', names=True)


plt.rcParams.update({'font.sans-serif': ['Noto Sans CJK JP', 'DejaVu Sans'],
                     'axes.spines.right': False, 'axes.spines.top': False,
                     'axes.unicode_minus': False, 'font.size': 10})
fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), constrained_layout=True)
fig.suptitle('Gazebo 拐角闭环    /    种子 42    /    仿真时间', ha='left', x=.08, fontsize=16)
for i, ax in enumerate(axes):
    ax.grid(axis='y', color='#E3E7EB')
    ax.set_xlim(0, 14 if i < 2 else 11)
    if i < 2:
        ax.axvspan(1.8, 3.6, color='#FFE6BD')
        ax.set_xticks(np.arange(0, 15, 1))
base = trace('plane-base')
recover = trace('plane-relock')
ax = axes[0]
ax.plot(base['t'], 100*base['err'], color='#AE4319', label='退化基线')
ax.plot(recover['t'], 100*recover['raw_err'], '--', color='#777B85', label='恢复组原始 Point-LIO')
ax.plot(recover['t'], 100*recover['err'], color='#007A75', label='恢复组反馈位置', linewidth=2)
ax.set_ylabel('位置误差 / cm')
ax.legend(ncol=3, loc='upper right', frameon=False)
ax.set_ylim(0, 105)
ax.text(1.9, 84, '单侧墙面', color='#77430D')
ax = axes[1]
for name, color, label in [('plane-relock', '#007A75', '观测恢复'), ('blocked-relock', '#7846A0', '持续遮挡')]:
    tr = trace(name)
    ax.plot(tr['t'], tr['speed'], color=color, label=label, linestyle='--' if 'blocked' in name else '-')
ax.set_ylim(-.03, .78)
ax.set_ylabel('车速 / (m/s)')
ax.legend(frameon=False, ncol=2, loc='upper right')
ax = axes[2]
for name, color, label in [('base', '#AE4319', '自转基线'), ('phase_gain', '#007A75', '补偿延迟后再调增益')]:
    tr = trace('spin-'+name)
    ax.plot(tr['t'], tr['spin'], color=color, label=label)
ax.set_ylim(-.3, 6.6)
ax.set_ylabel('底盘角速度 / (rad/s)')
ax.legend(frameon=False, ncol=2, loc='upper right')
ax.set_xlabel('运动开始后 / s')
fig.savefig(out/'comparison.png', dpi=150)
print(len(rows), 'runs,', sum(r['frames'] for r in rows), 'frames')
