#!/usr/bin/env python3
"""Report route completion, actuator validity and falsified disturbance budgets.

Report raw acceleration residuals alongside lower bounds after the two endpoint
velocity-error allowances. A percentile does not prove a deterministic bound.
The existing true/calf geometry audits remain separate from controller status.
"""
import argparse
import json
from pathlib import Path
import re

import numpy as np


def prediction_residuals(data, velocity_error, max_period, contact_phase=0.):
    """All valid noncontact holds, independently of corridor/filter admission."""
    data = np.atleast_1d(data)
    dt = np.diff(data['sim_time'])
    valid = ((dt > 0) & (dt <= max_period + 1e-9) &
             (data['valid'][:-1] != 0) & (data['valid'][1:] != 0) &
             (data['actuator_model_valid'][:-1] != 0))
    mode = data['mode'].astype(int)
    values = []
    for leg, bit in zip(('LF', 'RF', 'LH', 'RH'), (8, 4, 2, 1)):
        velocity = np.column_stack([data[f'{leg}_v_{axis}'] for axis in 'xyz'])
        acceleration = np.column_stack([data[f'{leg}_command_accel_{axis}'] for axis in 'xyz'])
        keep = (valid & ((mode[:-1] & bit) == 0) & ((mode[1:] & bit) == 0) &
                np.isfinite(velocity[:-1]).all(axis=1) & np.isfinite(velocity[1:]).all(axis=1) &
                np.isfinite(acceleration[:-1]).all(axis=1))
        if contact_phase:
            # Additional diagnostic only: retain the all-noncontact statistic.
            # Estimate phase from complete observed contact intervals, without
            # selecting samples by corridor validity or safety-filter success.
            phase = np.full(len(data), np.nan)
            airborne = np.flatnonzero((mode & bit) == 0)
            for interval in np.split(airborne, np.flatnonzero(np.diff(airborne) > 1) + 1):
                if len(interval) < 2 or interval[0] == 0 or interval[-1] == len(data) - 1:
                    continue
                start, end = data['sim_time'][interval[0]], data['sim_time'][interval[-1] + 1]
                if end > start:
                    phase[interval] = (data['sim_time'][interval] - start) / (end - start)
            keep &= (phase[:-1] >= contact_phase) & (phase[1:] <= 1 - contact_phase)
        residual = (velocity[1:][keep] - velocity[:-1][keep]) / dt[keep, None] - acceleration[:-1][keep]
        values.append(np.maximum(0., np.linalg.norm(residual, axis=1) - 2 * velocity_error / dt[keep]))
    return np.concatenate(values)


def analyze(trial):
    outcome = json.loads(trial.read_text())
    data = np.genfromtxt(trial.with_name(trial.stem + '_wbc.csv'), delimiter=',', names=True)
    task = trial.with_suffix('.task.info')
    match = re.search(r'^\s*safetyFilterDisturbanceBound\s+([\d.eE+-]+)', task.read_text(), re.M)
    if not match:
        raise ValueError(f'Missing tested disturbance budget: {task}')
    budget = float(match[1])
    settings = task.read_text()
    velocity_error = float(re.search(r'^\s*safetyFilterVelocityMeasurementError\s+([\d.eE+-]+)', settings, re.M)[1])
    max_period = float(re.search(r'^\s*safetyFilterMaxPeriod\s+([\d.eE+-]+)', settings, re.M)[1])
    all_predictions = prediction_residuals(data, velocity_error, max_period)
    all_raw = prediction_residuals(data, 0., max_period)
    contact_phase = float(re.search(r'^\s*corridorContactPhase\s+([\d.eE+-]+)', settings, re.M)[1])
    interior_predictions = prediction_residuals(data, velocity_error, max_period, contact_phase)
    interior_raw = prediction_residuals(data, 0., max_period, contact_phase)
    residual = np.concatenate([data[leg + '_residual_bound_lower'] for leg in ('LF', 'RF', 'LH', 'RH')])
    residual = residual[np.isfinite(residual)]
    statuses = np.concatenate([data[leg + '_safety_status'][(data['mode'].astype(int) & bit) == 0]
                               for leg, bit in zip(('LF', 'RF', 'LH', 'RH'), (8, 4, 2, 1))])
    log = trial.with_suffix('.launch.log').read_text(errors='replace')
    # The probe deliberately requests passive before flushing its files. MPC
    # can subsequently fail on the collapsed passive robot during this flush.
    # Keep raw totals, but identify failures before that documented cleanup.
    completed = trial.with_suffix('.probe_completed.json')
    intentional_cleanup = completed.exists() and json.loads(completed.read_text()).get('result') == 'passed'
    execution_log = log
    if intentional_cleanup and 'Switched from OCS2 State to passive' in log:
        execution_log = log.split('Switched from OCS2 State to passive', 1)[0]
    result = dict(trial=trial.stem, result=outcome['result'], speed_normalized=outcome['speed_normalized'],
                  disturbance_budget_m_s2=budget, residual_samples=len(residual),
                  residual_lower_median_p95_p99_max_m_s2=np.quantile(residual, [.5, .95, .99, 1]).tolist() if len(residual) else None,
                  residual_lower_exceeds_budget=int(np.sum(residual > budget)),
                  all_noncontact_prediction_samples=len(all_predictions),
                  all_noncontact_residual_raw_median_p95_p99_max_m_s2=(
                      np.quantile(all_raw, [.5, .95, .99, 1]).tolist() if len(all_raw) else None),
                  all_noncontact_residual_raw_exceeds_budget=int(np.sum(all_raw > budget)),
                  all_noncontact_residual_lower_median_p95_p99_max_m_s2=(
                      np.quantile(all_predictions, [.5, .95, .99, 1]).tolist() if len(all_predictions) else None),
                  all_noncontact_residual_lower_exceeds_budget=int(np.sum(all_predictions > budget)),
                  interior_prediction_samples=len(interior_predictions),
                  interior_residual_raw_median_p95_p99_max_m_s2=(
                      np.quantile(interior_raw, [.5, .95, .99, 1]).tolist() if len(interior_raw) else None),
                  interior_residual_raw_exceeds_budget=int(np.sum(interior_raw > budget)),
                  interior_residual_lower_median_p95_p99_max_m_s2=(
                      np.quantile(interior_predictions, [.5, .95, .99, 1]).tolist() if len(interior_predictions) else None),
                  interior_residual_lower_exceeds_budget=int(np.sum(interior_predictions > budget)),
                  observed_swing_samples=len(statuses), full_tube_samples=int(np.isin(statuses, [1, 13]).sum()),
                  model_mismatch_samples=int(np.sum(statuses == 17)),
                  actuator_prediction_valid_fraction=float(np.mean(data['actuator_model_valid'])),
                  wbc_invalid_samples=int(np.sum(data['valid'] == 0)),
                  support_pause_events=log.count('Support recovery retained'),
                  slowed_preview_events=log.count('Support recovery slowed'),
                  support_workspace_limits=log.count('Support workspace limited'),
                  mpc_cold_retry_events=log.count('MPC QP cold-start retry'),
                  mpc_cold_recovered_events=log.count('MPC QP cold-start recovered'),
                  mpc_failure_events=len(re.findall(r'Error : \[SqpSolver\]', log)),
                  intentional_passive_cleanup=intentional_cleanup,
                  mpc_failure_before_probe_cleanup=len(re.findall(r'Error : \[SqpSolver\]', execution_log)),
                  mpc_failure_after_probe_cleanup=len(re.findall(r'Error : \[SqpSolver\]', log[len(execution_log):])),
                  max_abs_roll=outcome['max_abs_roll'], max_abs_pitch=outcome['max_abs_pitch'])
    body = np.genfromtxt(trial.with_suffix('.csv'), delimiter=',', names=True, dtype=None, encoding='utf-8')
    forward = body[body['phase'] == 'forward']
    speeds = np.hypot(forward['vx'], forward['vy'])
    result['measured_forward_speed_p05_median_p95_m_s'] = (
        np.quantile(speeds, [.05, .5, .95]).tolist() if len(speeds) else None)
    manifest = json.loads(trial.with_suffix('.manifest.json').read_text())
    result['contact_schedule'] = manifest.get('trial.route', {})
    result['capture_incomplete'] = outcome.get('capture_incomplete',False)
    result['metadata_recovered'] = outcome.get('metadata_recovered',False)
    result['controller_sha256'] = manifest.get('install/ocs2_quadruped_controller/lib/ocs2_quadruped_controller/libocs2_quadruped_controller.so')
    for suffix, key in [('.calf_geometry.json', 'calf_audit'), ('.true_geometry.json', 'foot_audit')]:
        path = trial.with_suffix(suffix)
        if path.exists():
            audit = json.loads(path.read_text())
            if key == 'calf_audit':
                result[key] = dict(missing_frames=audit['missing_frames'], obstacles={
                    obstacle: {leg: dict(crossed_in_span=any(c['direction'] == outcome.get('obstacle_direction', 1) for c in item['crossings']),
                                        max_depth_mm=item['max_depth_mm'], penetration_over_1mm=item['penetration_over_1mm'])
                               for leg, item in legs.items()} for obstacle, legs in audit['obstacles'].items()})
            else:
                result[key] = {leg: value['scheduled_swing'] for leg, value in audit['legs'].items()}
                result['loaded_swing_near_obstacle'] = {
                    leg: value.get('loaded_swing_near_obstacle') for leg, value in audit['legs'].items()}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    results = [analyze(trial) for trial in args.trials]
    args.output.write_text(json.dumps(results, indent=2) + '\n')
    for result in results:
        quantiles = result['all_noncontact_residual_raw_median_p95_p99_max_m_s2']
        print(result['trial'], result['result'], 'raw_p95=', quantiles[1] if quantiles else None,
              'budget=', result['disturbance_budget_m_s2'],
              'lower_bound_exceed=', result['all_noncontact_residual_lower_exceeds_budget'])


if __name__ == '__main__':
    main()
