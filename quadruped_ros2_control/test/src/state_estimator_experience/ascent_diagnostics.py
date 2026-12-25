"""Stair10cm ascent and rear step diagnostics. Gazebo truth is for scoring only."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def analyze(folder):
    w = np.load(folder / 'wbc.npy')
    g = np.loadtxt(folder / 'Ground_Truth.csv', delimiter=',')
    t = w[:, 0]
    modes = w[:, 1].astype(int)
    force = w[:, 79:83]
    # Same first-passage window as handoff_report, including the first large tilt.
    x, y, z, q = g[:, 5:9].T
    tilt = np.rad2deg(np.arccos(np.clip(1 - 2*(x*x + y*y), -1, 1)))
    roll = np.rad2deg(np.arctan2(2*(q*x + y*z), 1 - 2*(x*x + y*y)))
    platform = (g[:, 2] > 4.55) & (g[:, 4] > .9) & (tilt < 20)
    endpoints = np.flatnonzero(platform | (tilt >= 35))
    end = endpoints[0] if endpoints.size else len(g)-1
    window = (g[:, 2] > 2.) & (np.arange(len(g)) <= end)
    sample = np.searchsorted(g[:, 0], w[:, 78]*1e9).clip(0, len(g)-1)
    active = window[sample] & (w[:, 78]*1e9 <= g[end, 0])
    if (not active.any() or not np.all(np.diff(t) > 0) or not np.all(np.diff(g[:, 0]) > 0)
            or not np.isfinite(force[active]).all()):
        raise ValueError(f'{folder}: missing or invalid ascent data')

    # Use controller estimates for distances and velocities on the straight +X course.
    vx = np.full(len(t), np.nan)
    vx[10:] = (w[10:, 222] - w[:-10, 222]) / (t[10:] - t[:-10])
    departures = np.flatnonzero((modes[:-1] == 15) & (modes[1:] != 15)) + 1
    events = []
    for leg in (2, 3):
        foot = 30 + 12*leg
        plan = 228 + 6*leg
        air = (modes & (8 >> leg)) == 0
        lifts = np.flatnonzero(~air[:-1] & air[1:]) + 1
        for i in np.flatnonzero(active[:-1] & air[:-1] & ~air[1:]):
            index = np.searchsorted(lifts, i, side='right')
            if not index:
                continue
            k = lifts[index-1]
            rise = w[i, plan+2] - w[k, foot+2]
            if not .045 < rise < .16:
                continue
            step = w[i, plan] - w[k, foot]
            # Use a fixed impact window, even when a strategy extends the
            # all-foot overlap. Measure load sharing at the actual transfer.
            stop = np.searchsorted(t, t[i+1]+.120-1e-6)
            next_index = np.searchsorted(departures, i+1)
            valid = (modes[i+1] == 15 and next_index < len(departures)
                     and active[departures[next_index]-1])
            if valid:
                transfer = departures[next_index]
                tail = slice(max(i+1, np.searchsorted(t, t[transfer]-.030-1e-6)), transfer)
            events.append(dict(
                trial=folder.parent.name, leg=['RL', 'RR'][leg-2], touchdown_s=round(t[i+1], 3),
                com_lead_at_lift_mm=round(1000*(w[k, 222]-w[k, foot]), 1),
                planned_travel_mm=round(1000*step, 1),
                shortfall_mm=round(1000*(w[i, plan]-w[i, foot]), 1),
                vx_before_mps=round(vx[i], 3),
                hind_peak_N=round(force[i+1:stop, leg].max(), 1),
                overlap_ms=round(1000*(t[transfer]-t[i+1]), 1) if valid else None,
                front_last30_N=round(force[tail, 3-leg].mean(), 2) if valid else None,
                hind_last30_N=round(force[tail, leg].mean(), 2) if valid else None))
    peaks = force[active].max(axis=1)
    # WBC feedforward torque, not measured motor torque. Count a control
    # period only once even if both hind calves reach the 12 Nm limit.
    calves = w[:, [14, 17]]
    saturated = (np.abs(calves) >= 12. - 1e-6).any(axis=1)
    consecutive = active[:-1] & active[1:]
    largest_change = np.abs(np.diff(calves, axis=0)[consecutive]).max()
    # Include the duration of each sample, separating disjoint scoring windows.
    low = active & ((force > 8).sum(1) < 2)
    changes = np.flatnonzero(np.diff(np.r_[False, low, False]))
    times = np.r_[t, t[-1]+np.median(np.diff(t))]
    longest = max(times[changes[1::2]] - times[changes[::2]], default=0.)
    trial = json.loads((folder / 'trial.json').read_text())
    seed = next(item.split(':=')[1] for item in trial['command'] if item.startswith('seed:='))
    graph = json.loads((folder / 'graph.json').read_text())
    if graph['/Ground_Truth']['sub'] != ['stair_recorder']:
        raise ValueError(f'{folder}: unexpected truth subscriber')
    report = json.loads((folder / 'course.json').read_text())
    if len(w) != report['wbc_frames'] or not report['stair_trot']:
        raise ValueError(f'{folder}: unexpected gait or WBC record length')
    stats = dict(trial=folder.parent.name, seed=seed, command_mps=round(.35*trial['speed'], 3),
                 passed=bool(platform[end] and not report['wbc_invalid']),
                 speed_mps=report['ascent_mps'], roll_deg=round(abs(roll[window]).max(), 2),
                 tilt_deg=round(tilt[window].max(), 2), min_vx_mps=round(np.nanmin(vx[active]), 3),
                 peak_N=round(peaks.max(), 1), p99_N=round(np.percentile(peaks, 99), 1),
                 low_support_pct=round(100*np.mean((force[active] > 8).sum(1) < 2), 2),
                 longest_low_ms=round(longest*1000, 2),
                 hind_calf_limit_frames=int((active & saturated).sum()),
                 hind_calf_max_delta_Nm=round(largest_change, 2),
                 hind_rises=len(events), invalid=report['wbc_invalid'],
                 max_gap_ms=round(np.diff(t[active]).max()*1000, 2))
    return stats, sorted(events, key=lambda e: e['touchdown_s'])


def write_rows(path, rows):
    if not rows:
        raise ValueError(f'No rows for {path}')
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('trials', type=Path, nargs='+')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    runs, steps = zip(*(analyze(path/'data') for path in args.trials))
    write_rows(args.output/'ascent.csv', runs)
    write_rows(args.output/'rear_steps.csv', [event for run in steps for event in run])
