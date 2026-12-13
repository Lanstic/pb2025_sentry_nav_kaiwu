"""Evaluate an isolated navigation leg against simulation truth."""
import math

import numpy as np

from disturbance import cross_track


def report(rows, goal, plan, recovery, duration):
    a = {k: np.array([r[k] for r in rows]) for k in rows[0]}
    t = a['t']
    event = np.flatnonzero(a['status'])
    end = event[0] if len(event) else len(rows)-1
    gate = np.flatnonzero(a['accepted'])
    finish = gate[0] if len(gate) else len(rows)-1
    track = np.column_stack((a['x'], a['y']))
    steps = np.diff(track, axis=0)
    travel = np.linalg.norm(steps, axis=1).sum()
    remaining = goal-track[0]
    dist = np.linalg.norm(remaining)
    direction = (plan[-1]-plan[-2]) if plan is not None else remaining
    if np.linalg.norm(direction) < .001:
        direction = remaining
    overshoot = (track-goal) @ (direction/max(np.linalg.norm(direction), 1e-9))
    xte = cross_track(track[:end+1], plan) if plan is not None else [math.nan]
    after = slice(end, None)
    settled = (a['v'] < .02) & (a['w'] < .02) & (a['cmd'] < 1e-6) & (a['cmd_w'] < 1e-6)
    last_second = (t > t[finish]-1.) & (t <= t[finish])
    ready = bool(len(gate) and settled[last_second].all() and
                 np.max(a['error'][last_second]) <= .075)
    def last(mask):
        indexes = np.flatnonzero(mask)
        return max(0., t[indexes[-1]]-t[end]) if len(indexes) else 0.
    def mean(key):
        return np.average(a[key][:-1], weights=np.diff(t))
    m = dict(status=int(a['status'][end]),
             outcome=('contact' if min(a['gap']) <= 0 else
                      'timeout' if not len(event) else 'returned'), recoveries=recovery, duration_s=t[-1],
             result_s=t[end] if len(event) else None, gate_s=t[finish] if len(gate) else None,
             result_m=a['error'][end] if len(event) else None, final_m=a['error'][-1],
             gate_m=a['error'][finish] if len(gate) else None, valid_gate=ready,
             gate_false_positive=bool(len(gate) and not ready), stale=bool(a['stale'].any()),
             stale_samples=int(a['stale'].sum()), stop_s=last(a['v'] >= .02),
             cmd_stop_s=last(a['cmd'] >= 1e-6), angular_stop_s=last(a['w'] >= .02),
             residual_m=np.linalg.norm(track[after]-track[end], axis=1).max(),
             residual_rad=np.max(abs(a['yaw'][after]-a['yaw'][end])),
             rest_m=np.linalg.norm(track[finish:]-track[finish], axis=1).max() if len(gate) else None,
             rest_rad=max(abs(a['yaw'][finish:]-a['yaw'][finish])) if len(gate) else None,
             overshoot_m=max(0., overshoot.max()), clearance_m=min(a['gap']),
             path_p95_m=np.percentile(xte, 95) if plan is not None else None,
             path_max_m=max(xte) if plan is not None else None,
             detour=travel/max(dist, 1e-9), distance_m=travel,
             endpoint_m=np.linalg.norm(plan[-1]-goal) if plan is not None else None,
             v_mean=mean('v'), v_max=max(a['v']), w_mean=mean('w'), w_max=max(a['w']),
             raw_max=max(a['raw']), cmd_max=max(a['cmd']),
             v_excess=int((a['v'] > .300001).sum()), w_excess=int((a['w'] > 1.500001).sum()),
             odom_lag_ms=np.median(a['odom_ms']), tf_lag_ms=np.median(a['tf_ms']),
             cloud_lag_ms=np.median(a['cloud_ms']), age_max_ms=max(a['age_ms']),
             visible_pct=100.*a['visible'].sum()/max(1, a['possible'].sum()),
             blind_s=np.diff(t)[(a['visible'][:-1] == 0) & (a['possible'][:-1]>0)].sum(),
             start_latency_s=duration)
    if not len(event):
        for k in ['stop_s', 'angular_stop_s', 'cmd_stop_s', 'residual_m', 'residual_rad']:
            m[k] = None
    m['gate_wait_s'] = t[finish]-t[end] if len(gate) else None
    m['switch_v'] = a['v'][0] if duration is not None else None
    m['switch_w'] = a['w'][0] if duration is not None else None
    m['first_move_s'] = next((r['t'] for r in rows if r['v']>.02), None)
    errors = []
    for reason, ok in [
        ('action', m['status']==4 and not recovery),
        ('moving_switch', duration is None or settled[0]), ('plan', plan is not None and m['endpoint_m']<=.04),
        ('clearance', m['clearance_m']>0.), ('speed', not m['v_excess'] and not m['w_excess']),
        ('early', not len(event) or m['status']!=4 or m['result_m']<=.10), ('overshoot', m['overshoot_m']<=.02),
        ('translation_stop', not len(event) or (m['stop_s']<=.5 and m['cmd_stop_s']<=.1)),
        ('stale', not m['stale']), ('gate', ready), ('rest', m['final_m']<=.075 and
            settled[finish:].all() and a['accepted'][finish:].all())]:
        if not ok:
            errors.append(reason)
    m['failures'] = '|'.join(errors)
    m['passed'] = not errors
    return m
