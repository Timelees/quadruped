"""Offline contact-event and force audit using existing WBC diagnostics."""
import json
import sys
from pathlib import Path

import numpy as np


def report(folder):
    w = np.load(folder / 'wbc.npy')
    g = np.loadtxt(folder / 'Ground_Truth.csv', delimiter=',')
    course = json.loads((folder / 'course.json').read_text())
    start = g[0, 0] * 1e-9 + 6
    end = course['tilt35_s']
    planned = w[:, 1].astype(int)
    x = np.interp(w[:, 78], g[:, 0] * 1e-9, g[:, 2])
    t = w[:, 78] - start
    stair = (t >= 0) & ((x > 2) & (x < 4.6) | (x > 6.1) & (x < 8.5))
    if end is not None:
        stair &= t <= end
    force = w[:, 79:83]
    predicted = np.linalg.norm(w[:, 18:30].reshape(-1, 4, 3), axis=2)
    if not stair.any():
        result = dict(stair_samples=0, first_tilt35_s=end)
        (folder / 'touchdown.json').write_text(json.dumps(result, indent=2) + '\n')
        return
    sample = np.where(stair[:, None], force, -np.inf)
    frame, leg = np.unravel_index(np.argmax(sample), sample.shape)
    bits = 8 >> np.arange(4)
    result = dict(stair_samples=int(stair.sum()),
                  first_tilt35_s=end,
                  peak=dict(time_s=float(t[frame]), x_m=float(x[frame]),
                            leg=['FL', 'FR', 'RL', 'RR'][leg], measured_N=float(force[frame, leg]),
                            planned_stance=bool(planned[frame] & bits[leg]),
                            wbc_force_norm_N=float(predicted[frame, leg])),
                  over_100N_fraction=float(np.mean(np.max(force[stair], axis=1) > 100.)))
    if w.shape[1] >= 261:
        effective = w[:, 256].astype(int)
        adjustments = w[:, 257:261].astype(int)
        result['adjusted_frames'] = int(np.count_nonzero(stair & (effective != planned)))
        for code, name in [(1, 'early'), (2, 'late'), (3, 'hold'), (4, 'probe')]:
            active = (adjustments == code) & stair[:, None]
            result[name + '_events'] = int(np.count_nonzero(active & ~np.vstack([np.zeros((1, 4), bool), active[:-1]])))
        probe = adjustments == 4
        exits = probe[:-1] & ~probe[1:] & stair[:-1, None]
        result['probe_exits'] = int(exits.sum())
        result['probe_loaded_at_exit'] = int((exits & (force[1:] >= 8.)).sum())
        result['hold_frames'] = int(((adjustments == 3).any(axis=1) & stair).sum())
    stance = (planned[:, None] & bits) != 0
    for name, mask in [('stance', stance), ('swing', ~stance)]:
        values = force[stair[:, None] & mask]
        if values.size:
            result[name + '_peak_N'] = float(values.max())
            result[name + '_p99_N'] = float(np.percentile(values, 99))
    if w.shape[1] == 273:
        confidence, target, mpc = np.split(w[:, 261:273], 3, axis=1)
        support = (effective[:, None] & bits) != 0
        # Exclude corrections made solely by clamping negative MPC targets.
        nominal = np.maximum(mpc, 0.) * support
        moved = np.abs(target - nominal).max(axis=1) > .5
        result['load_shift_frames'] = int((stair & moved).sum())
        result['low_support_frames'] = int((stair & ((confidence > .5).sum(axis=1) < 2)).sum())
        result['target_total_error_N'] = float(np.max(np.abs((target - nominal).sum(axis=1)[stair])))
        result['mean_target_wbc_gap_N'] = float(np.mean(np.abs(target - w[:, 20:30:3])[support & stair[:, None]]))
    print(folder, result)
    (folder / 'touchdown.json').write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        report(Path(arg))
