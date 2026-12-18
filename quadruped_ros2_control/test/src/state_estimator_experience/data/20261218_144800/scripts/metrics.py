"""RMSE in the shared world frame, with 1 m relative poses in local frames."""
import csv
from pathlib import Path
import sys

import numpy as np


def rotation(q):
    norm = np.linalg.norm(q, axis=1, keepdims=True)
    if np.any(norm < 1e-8):
        raise ValueError('Invalid quaternion')
    x, y, z, w = (q/norm).T
    return np.stack([1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w),
                     2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w),
                     2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)], axis=1).reshape(-1,3,3)


def errors(p, r, pe, re):
    delta = r.transpose(0,2,1) @ re
    angles = np.arccos(np.clip((np.trace(delta, axis1=1, axis2=2)-1)/2, -1, 1))
    return np.sqrt(np.mean(np.sum((p-pe)**2, axis=1))), np.sqrt(np.mean(angles**2))


def evaluate(data, duration):
    a = data[(data[:,0] >= 0) & (data[:,0] <= duration)]
    t = a[:,0]
    if (len(a) < 2 or not np.isfinite(a).all() or t[0] > .05 or
            duration-t[-1] > .05 or np.any(np.diff(t) <= 0) or np.diff(t).max() > .1):
        raise ValueError('Missing, nonfinite or discontinuous trajectory')
    g, e = a[:,1:8], a[:,8:15]
    r = rotation(g[:,3:])
    ate = errors(g[:,:3], r, e[:,:3], rotation(e[:,3:]))
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(g[:,:3],axis=0),axis=1))]
    end = s[s+1 <= s[-1]]+1
    if not len(end):
        raise ValueError('Less than one metre')
    j = np.searchsorted(s,end)
    u = ((end-s[j-1])/(s[j]-s[j-1]))[:,None]

    def relative(x):
        initial = x[:len(j)]
        inv = rotation(initial[:,3:]).transpose(0,2,1)
        lo, hi = x[j-1], x[j]
        # Shortest-arc normalized linear interpolation between neighbouring stamps.
        hi[np.sum(lo[:,3:]*hi[:,3:], axis=1)<0,3:] *= -1
        final = lo + u*(hi-lo)
        return (inv @ (final[:,:3]-initial[:,:3])[...,None])[:,:,0], inv @ rotation(final[:,3:])

    rpe = errors(*relative(g), *relative(e))
    yaw = np.unwrap(np.arctan2(r[:,1,0],r[:,0,0]))
    return dict(ATE_pos=ate[0], ATE_att=ate[1], RPE_pos=rpe[0], RPE_att=rpe[1],
                length=s[-1], yaw_deg=np.degrees(yaw[-1]-yaw[0]), min_z=g[:,2].min(),
                samples=len(t), pairs=len(j), max_gap=np.diff(t).max())


DURATIONS = dict(straight=40, left=35, right=30, circle=42, curve=100)
MODES = ('kf', 'eskf', 'sta')
FIELDS = ['ATE_pos','ATE_att','RPE_pos','RPE_att']


def sustained_low(trial):
    low = trial[:,3] < .22
    edges = np.diff(np.r_[0,low,0].astype(int))
    for i,j in zip(np.flatnonzero(edges==1), np.flatnonzero(edges==-1)):
        if trial[j-1,0]-trial[i,0] >= .25:
            return trial[i,0]
    return None


def summarize(root, prefix=None):
    rows = []
    for route, seconds in DURATIONS.items():
        for mode in MODES:
            file = root/mode/(route+'.npy')
            if not file.exists():
                continue
            duration_file = file.with_suffix('.duration')
            duration = float(duration_file.read_text()) if duration_file.exists() else float(seconds)
            if prefix is not None:
                duration = min(duration, prefix)
            data = np.load(file)
            trial = data[(data[:,0]>=0) & (data[:,0]<=duration)]
            row = dict(route=route, mode=mode, seconds=duration, status='ok')
            log = file.with_suffix('.log')
            if not len(trial):
                row['status'] = 'empty'
            elif sustained_low(trial) is not None:
                row['status'] = 'low_base'
                row['first_low_s'] = sustained_low(trial)
            elif log.exists() and prefix is None and 'Switched from OCS2 State to passive' in log.read_text(errors='replace'):
                row['status'] = 'safety_stop'
            else:
                try:
                    row.update(evaluate(data, duration))
                except ValueError as exc:
                    row['status'] = str(exc)
            rows.append(row)
            print(route, mode, row['status'], *(f'{row[k]:.7f}' for k in FIELDS+['length','yaw_deg'] if k in row))
    if not rows:
        raise ValueError('No runs in '+str(root))
    name = 'metrics.csv' if prefix is None else f'prefix_{prefix:g}.csv'
    with (root/name).open('w', newline='') as f:
        fields = ['route','mode','seconds','status','first_low_s',*FIELDS,
                  'length','yaw_deg','min_z','samples','pairs','max_gap']
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    for mode in MODES:
        values = [[r[k] for k in FIELDS] for r in rows if r['mode']==mode and r['status']=='ok']
        if len(values)==5:
            print('mean',mode,*np.mean(values,axis=0))


if __name__ == '__main__':
    summarize(Path(sys.argv[1]), float(sys.argv[2]) if len(sys.argv)>2 else None)
