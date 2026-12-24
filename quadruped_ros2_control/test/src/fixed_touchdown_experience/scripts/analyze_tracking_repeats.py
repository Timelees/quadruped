#!/usr/bin/env python3
"""Compute the four tracking metrics over all recorded forward swing samples."""
import argparse
import csv
import gzip
import json
from pathlib import Path
import re
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'terrainSafetyCorridor_test'))
import analyze_true_geometry as geometry
from plot_figures import forward_intervals

LEGS = ('LF', 'RF', 'LH', 'RH')


def write_csv(path, rows):
    if not rows:
        return
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def load_bounds(path):
    text = path.read_text()
    keys = dict(position='PositionBound', velocity='VelocityBound', coupling='CouplingBound',
                omega='CouplingGain', pe='PositionMeasurementError', ve='VelocityMeasurementError')
    return {name: float(re.search(r'(?m)^\s*safetyFilter'+key+r'\s+([\d.eE+-]+)', text)[1])
            for name, key in keys.items()}


def tube_ratio(position, velocity, bounds):
    """Maximum normalized entry inequality including configured measurement reserves."""
    b = bounds
    return np.maximum.reduce([
        (np.max(abs(position), axis=1)+b['pe'])/b['position'],
        (np.max(abs(velocity), axis=1)+b['ve'])/b['velocity'],
        (np.max(abs(position+velocity/b['omega']), axis=1)+b['pe']+b['ve']/b['omega'])/b['position'],
        (np.max(b['omega']*abs(position)+abs(velocity), axis=1)+b['omega']*b['pe']+b['ve'])/b['coupling']])


def aggregate(samples):
    error = np.array([s['truth_error_m'] for s in samples])
    finite = np.isfinite(error)
    core = np.array([s['core_phase'] for s in samples], dtype=bool)
    ratio = np.array([s['estimated_tube_ratio'] for s in samples])
    known_tube = core & np.isfinite(ratio)
    violation = finite & (error > .020)
    tube_violation = known_tube & (ratio > 1.+1e-8)
    return dict(samples=len(samples), truth_samples=int(finite.sum()), core_samples=int(core.sum()),
                core_tube_unknown_samples=int((core & ~known_tube).sum()),
                peak_error_m=float(error[finite].max()) if finite.any() else None,
                rms_error_m=float(np.sqrt(np.mean(error[finite]**2))) if finite.any() else None,
                above20_fraction=float(violation[finite].mean()) if finite.any() else None,
                core_tube_violation_fraction=float(tube_violation[known_tube].mean()) if known_tube.any() else None)


def analyze(path):
    stem = path.with_suffix('')
    result = json.loads(path.read_text())
    bounds = load_bounds(stem.with_suffix('.task.info'))
    rows = list(csv.DictReader(stem.with_name(stem.name+'_wbc.csv').open()))
    times = np.array([float(r['sim_time']) for r in rows])
    ros = np.array([float(r['ros_time']) for r in rows])
    modes = np.array([int(float(r['mode'])) for r in rows])
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError(f'{stem}: missing or nonmonotone WBC timestamps')
    forward = np.zeros(len(rows), dtype=bool)
    for lo, hi in forward_intervals(path):
        forward |= (ros >= lo) & (ros <= hi)
    stamps, feet = geometry.true_feet(stem.with_name(stem.name+'_gz_poses.csv'))
    right = np.searchsorted(stamps, ros).clip(1, len(stamps)-1)
    valid_truth = (ros >= stamps[0]) & (ros <= stamps[-1]) & (stamps[right]-stamps[right-1] <= .020)
    spline_logged = 'LF_spline_p_x' in rows[0]
    samples, swings = [], []
    for li, (leg, bit) in enumerate(zip(LEGS, (8, 4, 2, 1))):
        swing = (modes & bit) == 0
        starts = np.flatnonzero(swing & ~np.r_[False, swing[:-1]])
        ends = np.flatnonzero(swing & ~np.r_[swing[1:], False])+1
        actual = np.column_stack([np.interp(ros, stamps, feet[:, li, axis]) for axis in range(3)])
        target = np.array([[float(r[f'{leg}_pd_{axis}']) for axis in 'xyz'] for r in rows])
        measured = np.array([[float(r[f'{leg}_p_{axis}']) for axis in 'xyz'] for r in rows])
        velocity = np.array([[float(r[f'{leg}_v_{axis}']) for axis in 'xyz'] for r in rows])
        if spline_logged:
            reference_p = np.array([[float(r[f'{leg}_spline_p_{axis}']) for axis in 'xyz'] for r in rows])
            reference_v = np.array([[float(r[f'{leg}_spline_v_{axis}']) for axis in 'xyz'] for r in rows])
        else:
            reference_p = target
            reference_v = np.array([[float(r[f'{leg}_vd_{axis}']) for axis in 'xyz'] for r in rows])
        ratio = tube_ratio(measured-reference_p, velocity-reference_v, bounds)
        errors = np.linalg.norm(actual-target, axis=1)
        errors[~valid_truth] = np.nan
        for number, (start, end) in enumerate(zip(starts, ends)):
            indexes = np.arange(start, end)[forward[start:end]]
            if not len(indexes):
                continue
            # The logged certificate state marks contact transitions in every mode.
            current = [dict(trial=stem.name, leg=leg, swing=number, time_s=times[i],
                            core_phase=int(float(rows[i][leg+'_certificate_state'])) != 0,
                            truth_error_m=errors[i], estimated_tube_ratio=ratio[i])
                       for i in indexes]
            samples.extend(current)
            swings.append(dict(trial=stem.name, leg=leg, swing=number,
                               complete=bool(start > 0 and end < len(rows)), **aggregate(current)))
    summary = dict(trial=stem.name, scenario=result['scenario'],
                   tube_reference='spline' if spline_logged else 'nominal_wbc',
                   mode=result['safety_filter'], seed=int(re.search(r'seed(\d+)', stem.name)[1]),
                   result=result['result'], swings=len(swings), **aggregate(samples))
    return summary, swings, samples


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, required=True)
    args = parser.parse_args()
    output = args.data/'analysis'
    output.mkdir(exist_ok=True)
    results, swings = [], []
    protocol = json.loads((args.data/'protocol.json').read_text())
    with gzip.open(output/'samples.csv.gz', 'wt', newline='') as stream:
        writer = None
        for path in sorted(args.data.glob('seed*_*.json')):
            if not re.fullmatch(r'seed\d+_(off|hocbf|full)', path.stem):
                continue
            manifest = json.loads(path.with_suffix('.manifest.json').read_text())
            library = next(k for k in protocol['fingerprints'] if k.endswith('libocs2_quadruped_controller.so'))
            if manifest.get(library) != protocol['fingerprints'][library]:
                raise ValueError(f'{path}: mismatched installed controller hash')
            summary, leg_swings, samples = analyze(path)
            results.append(summary); swings.extend(leg_swings)
            if samples:
                if writer is None:
                    writer = csv.DictWriter(stream, fieldnames=list(samples[0])); writer.writeheader()
                writer.writerows(samples)
    if not results:
        raise ValueError('No completed trials')
    write_csv(output/'trials.csv', results)
    write_csv(output/'swings.csv', swings)
    (output/'definitions.json').write_text(json.dumps(dict(
        sample_scope='All four-leg scheduled swings during forward motion, including incomplete and failed runs.',
        core_scope='Production certificate_state != 0, excluding declared contact transitions.',
        truth='Euclidean error from Gazebo foot centre to applied WBC target. Interpolation gaps <=20 ms.',
        above20='Fraction of finite position errors strictly above the 20 mm planning allowance.',
        tube='Fraction of evaluable core samples violating the joint estimated p/v entry inequalities with measurement reserves. Uses the accepted spline when logged, otherwise the nominal WBC target.',
        replication='Independent simulator launches. Missing truth and unknown core ratios are excluded from the respective denominators and counted separately.'), indent=2)+'\n')
    print(f'Analyzed {len(results)} trials, {len(swings)} swings')


if __name__ == '__main__':
    main()
