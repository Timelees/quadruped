#!/usr/bin/env python3
"""Serial multivelocity stair/obstacle acceptance. Run from a sourced ROS workspace.

Freeze controller/configuration hashes, preserve failures, and resume only the
same protocol. A passing probe alone is insufficient: audit attitude, dynamics,
in-span crossings and sampled foot/calf geometry. Report tube residual separately.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from analyze_support_recovery import analyze

HERE = Path(__file__).resolve().parent
ROOT = next(path for path in HERE.parents if (path/'install/ocs2_quadruped_controller').is_dir())
GROUPS = {
    'route10': ('log/ab_delta_20261126/route10.sdf', -6.3, 5),
    'isolated12': ('log/swing_dynamics_20261126/isolated12.sdf', -2.3, 1),
    'isolated10': ('log/swing_dynamics_20261126/isolated10.sdf', -2.3, 1),
    'isolated8': ('log/swing_dynamics_20261126/isolated8.sdf', -2.3, 1),
    'stairs': ('src/quadruped_ros2_control/libraries/gz_quadruped_playground/worlds/stair10cm.sdf', 4.95, None),
}
LIB = 'install/ocs2_quadruped_controller/lib/ocs2_quadruped_controller/libocs2_quadruped_controller.so'
CONFIG = 'src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def accepted(row, returncode, expected_sha, obstacles, stairs=False):
    calf, feet = row.get('calf_audit', {}), row.get('foot_audit', {})
    all_boxes = calf.get('obstacles', {})
    route_boxes = ({name: legs for name, legs in all_boxes.items() if name.startswith('stair_')}
                   if stairs else all_boxes)
    audits = row.get('audit_returncodes', {})
    return bool(len(audits) == 2 and all(code == 0 for code in audits.values()) and
        returncode == 0 and row['result'] == 'passed' and
        not row['capture_incomplete'] and not row['metadata_recovered'] and
        row['controller_sha256'] == expected_sha and row['wbc_invalid_samples'] == 0 and
        row['mpc_failure_before_probe_cleanup'] == 0 and
        row['max_abs_roll'] <= .35 and row['max_abs_pitch'] <= .4 and
        calf.get('missing_frames') == 0 and len(route_boxes) == obstacles and
        len(feet) == 4 and all(len(legs) == 4 and all(
            leg['penetration_over_1mm'] == 0 for leg in legs.values())
            for legs in all_boxes.values()) and all(
            leg['crossed_in_span'] for legs in route_boxes.values() for leg in legs.values()) and all(
            leg['penetration_below_minus_1mm_samples'] == 0 for leg in feet.values()))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir', required=True, type=Path)
    p.add_argument('--speeds', nargs='+', type=float, default=[1., .7, .4],
                   help='Normalized operator requests, not measured m/s')
    p.add_argument('--groups', nargs='+', choices=GROUPS, default=list(GROUPS))
    p.add_argument('--repeats', type=int, default=5)
    p.add_argument('--seed-start', type=int, default=601)
    p.add_argument('--domain', type=int, default=227)
    p.add_argument('--sim-seconds', type=float, default=150.)
    for option in ('actuator-substep-prediction', 'static-friction-compensation'):
        p.add_argument('--'+option, choices=['on','off'],
                       help='Freeze an explicit trial override; omission uses production defaults')
    args = p.parse_args()
    if args.repeats < 1 or not 0 < args.sim_seconds < float('inf') or any(not 0 < speed <= 1 for speed in args.speeds):
        p.error('Positive repeats and speeds in (0,1] required')
    overrides = {option: getattr(args, option.replace('-','_')) for option in
        ('actuator-substep-prediction','static-friction-compensation')
        if getattr(args, option.replace('-','_')) is not None}
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    files = [LIB, 'install/elevation_mapping/lib/elevation_mapping/elevation_mapping',
             'install/convex_plane_decomposition/lib/libconvex_plane_decomposition.a',
             'install/convex_plane_decomposition_ros/lib/convex_plane_decomposition_ros/convex_plane_decomposition_ros_node',
             'src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/config/convex_plane_decomposition.yaml',
             'src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/config/elevation_mapping.yaml',
             *[CONFIG+name for name in ('task.info', 'gait.info', 'reference.info')],
             *[GROUPS[group][0] for group in args.groups]]
    # Include runner/auditors: a resumed suite must use the same verdict logic.
    files += [str(path.relative_to(ROOT)) for path in (Path(__file__).resolve(),
        HERE/'run_trial.py', HERE/'scenario_probe.py', HERE/'analyze_support_recovery.py',
        HERE/'analyze_calf_geometry.py', HERE/'analyze_true_geometry.py')]
    hashes = {name: digest(ROOT/name) for name in files}
    plan = dict(hashes=hashes, speeds=args.speeds, groups=args.groups,
        repeats=args.repeats, seed_start=args.seed_start, domain=args.domain,
        spawn_yaw_radians={group: 0. if group=='stairs' else math.pi for group in args.groups},
        hold_seconds=10., roll_limit_rad=.35, pitch_limit_rad=.4,
        geometry_penetration_limit_mm=1., support_gait='loaded production default',
        sim_seconds=args.sim_seconds, overrides=overrides)
    protocol = out/'protocol.json'
    if protocol.exists():
        if json.loads(protocol.read_text()) != plan:
            raise RuntimeError('Frozen suite differs; use a new output directory')
    else:
        protocol.write_text(json.dumps(plan, indent=2)+'\n')
    rows = []
    env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1',
               PYTHONDONTWRITEBYTECODE='1', MPLCONFIGDIR='/tmp/quadruped_matplotlib')
    for speed in args.speeds:
        for group in args.groups:
            world, target, obstacles = GROUPS[group]
            stairs = group == 'stairs'
            if stairs:
                obstacles = sum(model.get('name', '').startswith('stair_') and
                    model.findtext('static', '').strip().lower() in ('true', '1')
                    for model in ET.parse(ROOT/world).getroot().findall('./world/model'))
                if not obstacles:
                    raise RuntimeError('Stair world contains no static stair_ boxes')
            for seed in range(args.seed_start, args.seed_start+args.repeats):
                if any(digest(ROOT/name) != value for name, value in hashes.items()):
                    raise RuntimeError('Controller, configuration or protocol changed during suite')
                trial = out/f'{group}_input{speed:g}_s{seed}.json'
                record = trial.with_suffix('.acceptance.json')
                if record.exists():
                    row = json.loads(record.read_text())
                    if not row['stability_acceptance']:
                        raise RuntimeError(f'Preserved failed trial: {trial}')
                else:
                    if trial.exists():
                        raise RuntimeError(f'Existing unaudited trial requires review: {trial}')
                    cmd = [sys.executable, str(HERE/'run_trial.py'), '--scenario', 'stairs' if stairs else 'obstacle',
                        '--world', world, '--target', str(target), '--speed', str(speed),
                        '--yaw', str(plan['spawn_yaw_radians'][group]),
                        '--sim-seconds', str(args.sim_seconds), '--hold-seconds', '10', '--stop-on-passive',
                        '--seed', str(seed), '--domain', str(args.domain), '--output', str(trial)]
                    for option, value in overrides.items():
                        cmd.extend(['--'+option, value])
                    if group == 'route10':
                        cmd.append('--obstacle-lane-hold')
                    print(f'START {trial.stem}', flush=True)
                    with trial.with_suffix('.driver.log').open('x') as log:
                        returncode = subprocess.run(cmd, cwd=ROOT, env=env, stdout=log,
                                                    stderr=subprocess.STDOUT).returncode
                    if not trial.exists():
                        raise RuntimeError(f'Missing trial outcome; inspect {trial.stem}.driver.log')
                    audit_returncodes = {}
                    calf_args = ['--include-stairs', '--stair-entry-crossings'] if stairs else []
                    for script, extra in [('analyze_calf_geometry.py', calf_args),
                        ('analyze_true_geometry.py', ['--world', str(trial.with_suffix('.world.sdf'))])]:
                        with trial.with_suffix('.'+script.removesuffix('.py')+'.log').open('x') as log:
                            audit_returncodes[script] = subprocess.run(
                                [sys.executable, str(HERE/script), str(trial), *extra],
                                cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT).returncode
                    row = analyze(trial)
                    if stairs and trial.with_suffix('.calf_geometry.json').exists():
                        # Stair trials have no obstacle_direction; summarize their
                        # explicit +X entry crossings without changing bar verdicts.
                        calf = json.loads(trial.with_suffix('.calf_geometry.json').read_text())
                        for name, legs in calf['obstacles'].items():
                            if name.startswith('stair_'):
                                for leg, item in legs.items():
                                    row['calf_audit']['obstacles'][name][leg]['crossed_in_span'] = any(
                                        crossing['direction'] == 1 for crossing in item['crossings'])
                        row['calf_crossing_reference'] = calf['crossing_reference']
                    row['audit_returncodes'] = audit_returncodes
                    row['stability_acceptance'] = accepted(row, returncode, hashes[LIB], obstacles, stairs)
                    row['returncode'] = returncode
                    record.write_text(json.dumps(row, indent=2)+'\n')
                rows.append(row)
                (out/'summary.json').write_text(json.dumps(rows, indent=2)+'\n')
                residual = row['all_noncontact_residual_raw_median_p95_p99_max_m_s2']
                p95 = f'{residual[1]:.3f}' if residual else 'unavailable'
                print(f"AUDIT {trial.stem}: stable={row['stability_acceptance']} "
                      f"roll={row['max_abs_roll']:.3f} pitch={row['max_abs_pitch']:.3f} "
                      f"raw_acceleration_residual_p95={p95} "
                      f"lower_bound_over_budget={row['all_noncontact_residual_lower_exceeds_budget']}", flush=True)
                if not row['stability_acceptance']:
                    raise SystemExit('Failed acceptance. Preserve evidence and revise before a new suite.')
    print(f'COMPLETE {len(rows)}/{len(rows)} passed; residual budget reported separately.', flush=True)


if __name__ == '__main__':
    main()
