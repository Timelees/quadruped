"""RMSE in the shared world frame, with 1 m relative poses in local frames."""
import csv
import re
from pathlib import Path
import sys

import numpy as np

from paired_run import DURATION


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


# SI units used by the paper comparisons. RPE is an error over a distance,
# not a percentage or an error divided by the segment length.
UNITS = dict(ATE_pos='m', ATE_att='rad', RPE_pos='m', RPE_att='rad')


def evaluate(data, duration, *, rpe_distance=1.0):
    if not np.isfinite(rpe_distance) or rpe_distance <= 0:
        raise ValueError('RPE distance must be finite and positive')
    a = data[(data[:,0] >= 0) & (data[:,0] <= duration)]
    t = a[:,0]
    if (len(a) < 2 or not np.isfinite(a).all() or t[0] > .05 or
            duration-t[-1] > .05 or np.any(np.diff(t) <= 0) or np.diff(t).max() > .1):
        raise ValueError('Missing, nonfinite or discontinuous trajectory')
    g, e = a[:,1:8], a[:,8:15]
    r = rotation(g[:,3:])
    ate = errors(g[:,:3], r, e[:,:3], rotation(e[:,3:]))
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(g[:,:3],axis=0),axis=1))]
    end = s[s+rpe_distance <= s[-1]]+rpe_distance
    if not len(end):
        raise ValueError(f'Less than {rpe_distance:g} metre RPE distance')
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


FIELDS = ['ATE_pos','ATE_att','RPE_pos','RPE_att']


def sustained_low(trial):
    low = trial[:,3] < .22
    edges = np.diff(np.r_[0,low,0].astype(int))
    for i,j in zip(np.flatnonzero(edges==1), np.flatnonzero(edges==-1)):
        if trial[j-1,0]-trial[i,0] >= .25:
            return trial[i,0]
    return None


METHODS = ['KF', 'InEKF', 'IterEKF', 'UKF', 'ESKF', 'ESKF+STA', 'OPESKF', 'InEKF-MO Start']


def export_raw(folder, raw, packet):
    """Keep all common timestamps and original world poses, including warm-up."""
    poses = packet[:, 6:62].reshape(len(raw), len(METHODS), 7)
    for i, name in enumerate(['Gazebo', *METHODS]):
        pose = raw[:, 1:8] if i == 0 else poses[:, i-1]
        np.savetxt(folder/f'{name}.csv', np.column_stack((raw[:, 0], pose)),
                   delimiter=',', header='time_s,x_m,y_m,z_m,qx,qy,qz,qw', comments='', fmt='%.17g')

    np.savetxt(folder/'runtime_us.csv', np.column_stack((raw[:, 0], packet[:, 62:])),
               header=','.join(['time_s', *METHODS, 'shared_contact']), comments='', delimiter=',',
               fmt=['%.17g'] + ['%.3f']*(len(METHODS)+1))


def trial(root, route, seed):
    folder = root/route/'compare'
    path = folder/route
    duration = DURATION[route]
    config = folder/'share/cyberdog_description/config'
    task = (config/'ocs2/task.info').read_text()
    log = path.with_suffix('.log').read_text(errors='replace')
    angles = re.findall(r'(\w+) startup yaw=([-.+\deE]+)', log)
    expected = ['invariant_ekf', 'iterated_ekf', 'ukf', 'enhanced_eskf',
                'eskf_sta', 'opeskf', 'invariant_ekf_mo']
    if ([name for name, _ in angles] != expected or len(set(a for _, a in angles)) != 1
            or 'InEKF-MO Start dual prediction enabled' not in log
            or 'Switch to gait: trot' not in log
            or log.count("ESKF motion mask=31 shadow=1") != 7
            or "ESKF variant A shadow=0" not in log
            or 'synchronous_simulation_mpc: true' not in (config/'gazebo.yaml').read_text()
            or path.with_suffix('.subscribers').read_text().splitlines() != ['flat_trial']
            or int((folder/'seed.txt').read_text()) != seed
            or int(path.with_suffix('.duration').read_text()) != duration):
        raise ValueError(f'Check simulation settings and startup angles in {path}')
    xy = [float(re.search(rf'(?m)^ +initial{k} +(\S+)', task)[1]) for k in 'XY']
    raw = np.load(path.with_suffix('.npy'))
    data = np.load(path.with_suffix('.eight.npy'))
    version = data[0, 0]
    if (abs(raw[0, 0]+6) > .01 or data.shape != (len(raw), {53: 62, 54: 71}.get(version))
            or np.any(data[:, 0] != version)
            or not np.isfinite(raw).all() or not np.isfinite(data).all()):
        raise ValueError(f'Invalid reference or comparison packet in {path}')
    origin = raw[0, 1:3] - xy
    raw[:, 1:3] -= origin
    use = (raw[:, 0] >= 0) & (raw[:, 0] <= duration)
    ref = raw[use, :8]
    np.testing.assert_allclose(ref[:, 0], np.arange(200*duration+1)/200, atol=1e-9, rtol=0)
    status = 'safety_stop' if 'Switched from OCS2 State to passive' in log else (
        'low_base' if sustained_low(ref) is not None else 'ok')
    poses = data[use, 6:62].reshape(-1, len(METHODS), 7)
    norms = np.linalg.norm(poses[:, :, 3:], axis=2)
    np.testing.assert_allclose(norms[:, 1:], 1., atol=1e-6, rtol=0)
    np.testing.assert_allclose(norms[:, 0], 1., atol=1e-3, rtol=0)
    poses[:, :, 3:] /= norms[:, :, None]
    runtime = data[use, 62:] if version == 54 else None
    return ref, poses, status, float(angles[0][1]), origin, runtime


def save(path, rows):
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def timing_rows(samples, names=(*METHODS, 'shared_contact')):
    """Each row describes one update. Shared contact is measured once per tick."""
    for name, us in zip(names, samples.T):
        median, p95, p99 = np.percentile(us, [50, 95, 99])
        yield dict(method=name, frames=len(us), mean_us=us.mean(), median_us=median,
                   p95_us=p95, p99_us=p99, max_us=us.max(), total_ms=us.sum()/1000,
                   mean_cycle_pct=100*us.mean()/5000, over_5ms=int(np.sum(us > 5000)))


def analyze(root):
    seed = int((root/'straight/compare/seed.txt').read_text())
    out = root/'results'
    out.mkdir(exist_ok=True)
    scores, valid = [], []
    timings, per_route = [], []
    for index, route in enumerate(DURATION, 1):
        ref, poses, status, yaw, origin, runtime = trial(root, route, seed)
        if runtime is not None:
            if np.any(runtime <= 0):
                raise ValueError(f'Missing runtime in {route}')
            timings.append(runtime)
            per_route.extend(dict(route=route, status=status, **r) for r in timing_rows(runtime))
        values = np.full((len(METHODS), len(FIELDS)), np.nan)
        for i, method in enumerate(METHODS):
            # Complete low-base runs remain available for diagnosis only.
            if status != 'safety_stop':
                m = evaluate(np.c_[ref, poses[:, i]], DURATION[route])
                values[i] = [m[k] for k in FIELDS]
            scores.append(dict(id=index, route=route, seed=seed, status=status, frames=len(ref),
                               gazebo_origin_x_m=origin[0], gazebo_origin_y_m=origin[1],
                               startup_yaw_rad=yaw if i else 0., method=method, **dict(zip(FIELDS, values[i]))))
        if status == 'ok':
            valid.append(values)
        print(index, route, status, len(ref))
    if timings:
        if len(timings) != len(DURATION):
            raise ValueError('Cannot combine timed and untimed trials')
        save(out/'runtime_scenarios.csv', per_route)
        samples = np.concatenate(timings)
        pooled = list(timing_rows(samples))
        combined = samples[:, :-1] + samples[:, -1:]
        save(out/'runtime_with_contact.csv', list(timing_rows(combined, METHODS)))
        for row, average in zip(pooled, np.mean([t.mean(axis=0) for t in timings], axis=0)):
            row['equal_route_mean_us'] = average
        save(out/'runtime_summary.csv', pooled)
    save(out/'scenarios.csv', scores)
    means = np.mean(valid, axis=0)
    save(out/'summary.csv', [dict(method=name, courses=len(valid), **dict(zip(FIELDS, row)))
                             for name, row in zip(METHODS, means)])
    print(means*1000)


if __name__ == '__main__':
    analyze(Path(sys.argv[1]))
