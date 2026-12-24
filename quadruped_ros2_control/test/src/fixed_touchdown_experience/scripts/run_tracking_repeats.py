#!/usr/bin/env python3
"""Repeat natural-perception obstacle trials without building or changing control parameters."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--replicates', type=int, default=10)
    parser.add_argument('--seed-start', type=int, default=300)
    parser.add_argument('--modes', choices=['off', 'hocbf', 'full'], nargs='+', default=['off', 'hocbf', 'full'])
    parser.add_argument('--height', type=float, default=.10)
    parser.add_argument('--speed', type=float, default=.175)
    parser.add_argument('--domain', type=int, default=218)
    parser.add_argument('--resume', action='store_true')
    args = parser.parse_args()
    if args.replicates < 1:
        parser.error('replicates must be positive')
    if len(set(args.modes)) != len(args.modes):
        parser.error('modes must be unique')
    root = next(p for p in Path(__file__).resolve().parents if (p/'src/quadruped_ros2_control/controllers').is_dir())
    robot = root/'src/quadruped_ros2_control/descriptions/cyberdog_description'
    files = [root/'install/ocs2_quadruped_controller/lib/ocs2_quadruped_controller/libocs2_quadruped_controller.so']
    files += [robot/'config/ocs2'/name for name in ('task.info', 'gait.info', 'reference.info')]
    files += [robot/'xacro'/name for name in ('gazebo.xacro', 'leg.xacro', 'const.xacro')]
    fingerprint = {str(p.relative_to(root)): sha(p) for p in files}
    protocol = dict(replicates=args.replicates, seed_start=args.seed_start, height_m=args.height,
                    speed_mps=args.speed, modes=args.modes, fingerprints=fingerprint,
                    selection='All recorded four-leg forward swing samples, including incomplete/failing swings.',
                    trial_order='Seed blocks; rotate mode order by seed index; no outcome-dependent reruns.',
                    claim='Sampled tracking containment and route completion; no continuous invariant-tube proof.')
    args.data.mkdir(parents=True, exist_ok=args.resume)
    protocol_path = args.data/'protocol.json'
    if protocol_path.exists():
        if json.loads(protocol_path.read_text()) != protocol:
            raise ValueError('Protocol or installed controller/configuration differs from the existing batch')
    else:
        protocol_path.write_text(json.dumps(protocol, indent=2)+'\n')
    # One Gazebo runner per batch; completed physical failures are never retried.
    with (args.data/'runner.lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        completed = 0
        for index in range(args.replicates):
            offset = index % len(protocol['modes'])
            modes = protocol['modes'][offset:] + protocol['modes'][:offset]
            for mode in modes:
                if any(sha(p) != fingerprint[str(p.relative_to(root))] for p in files):
                    raise RuntimeError('Controller/configuration changed during acquisition')
                stem = args.data/f'seed{args.seed_start+index}_{mode}'
                if stem.with_suffix('.json').exists():
                    record = json.loads(stem.with_suffix('.json').read_text())
                else:
                    if stem.with_suffix('.protocol.json').exists():
                        raise RuntimeError(f'Incomplete attempt retained at {stem}; inspect before retrying')
                    command = [sys.executable, str(Path(__file__).with_name('run_experiment.py')),
                               '--output', str(stem.resolve()), '--height', str(args.height), '--speed', str(args.speed),
                               '--seconds', '65', '--seed', str(args.seed_start+index), '--safety', mode,
                               '--domain', str(args.domain)]
                    with stem.with_suffix('.driver.log').open('w') as log:
                        code = subprocess.run(command, cwd=root, env=dict(os.environ), stdout=log,
                                              stderr=subprocess.STDOUT).returncode
                    if not stem.with_suffix('.json').exists():
                        raise RuntimeError(f'No result from {stem}, exit={code}; original attempt retained')
                    record = json.loads(stem.with_suffix('.json').read_text())
                if record['result'] in ('driver_error', 'probe_error', 'infrastructure_failure'):
                    raise RuntimeError(f'Infrastructure error in {stem}; do not count as robot failure')
                completed += 1
                print(f'{completed}/{len(args.modes)*args.replicates} {stem.name}: {record["result"]}', flush=True)
        print('Acquisition complete. Analyze all retained results.', flush=True)


if __name__ == '__main__':
    main()
