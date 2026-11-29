#!/usr/bin/env python3
# 文件功能：准备并运行验收场景，核对控制器库与 ROS overlay，保留运行协议和结果。
# 输入输出：输入世界、参考配置和命令行选项；生成场景副本及验收目录，可仅准备，不在脚本内构建。
"""Prepare/run the 2--10 cm, 0.25 m/s Gazebo acceptance route. Never builds."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import xml.etree.ElementTree as ET


# 函数功能：复制并调整验收世界的障碍高度、速度和可选显露条件，返回世界路径及协议；保留源世界不变。
def prepare(world, output, reference, reveal_height=None, reveal_phase=.10, real_time_factor=None,
            isolate_reveal=False):
    output.mkdir(parents=True, exist_ok=False)
    tree = ET.parse(world)
    scene = tree.getroot().find('world')
    clock_rate = scene.find('./physics/real_time_factor')
    if real_time_factor is not None:
        clock_rate.text = str(real_time_factor)
    records = []
    for model in list(scene.findall('model')):
        match = re.fullmatch(r'thin_obstacle_(\d+)cm', model.get('name', ''))
        if not match:
            continue
        cm = int(match[1])
        if cm > 10:
            scene.remove(model)
            continue
        size = list(map(float, model.findtext('.//collision/geometry/box/size').split()))
        pose = list(map(float, model.findtext('pose').split()))
        if cm not in (2, 4, 6, 8, 10) or abs(size[2]-cm/100) > 1e-9 or pose[3:] != [0., 0., 0.]:
            raise ValueError('Unsupported obstacle geometry')
        source_pose = pose.copy()
        pose[2] = size[2]/2
        model.find('pose').text = ' '.join(map(str, pose))
        records.append(dict(name=model.get('name'), source_pose=source_pose, pose=pose, size=size, top_m=cm/100))
    if sorted(round(r['top_m']*100) for r in records) != [2, 4, 6, 8, 10]:
        raise ValueError('Expected exactly five barriers')
    if isolate_reveal:
        if reveal_height is None:
            raise ValueError('Isolating a barrier requires a reveal height')
        for record in records:
            if round(100*record['top_m']) != reveal_height:
                scene.remove(scene.find(f"model[@name='{record['name']}']"))
        records = [record for record in records if round(100*record['top_m']) == reveal_height]
    # The existing collector masks the obstacle named thin_obstacle for controlled reveal.
    scene.find(f"model[@name='thin_obstacle_{reveal_height or 2}cm']").set('name', 'thin_obstacle')
    destination = output/'five_heights.sdf'
    tree.write(destination, encoding='unicode')
    scale = float(re.search(r'(?m)^targetDisplacementVelocity\s+([0-9.]+)', reference.read_text())[1])
    if scale < .25:
        raise ValueError('Configured forward speed limit is below 0.25 m/s')
    manifest = dict(source_world=str(world.resolve()), source_sha256=hashlib.sha256(world.read_bytes()).hexdigest(),
                    test_world_sha256=hashlib.sha256(destination.read_bytes()).hexdigest(), obstacles=records,
                    requested_forward_mps=.25, velocity_scale_mps=scale, normalized_forward=.25/scale,
                    simulator_real_time_factor=float(clock_rate.text),
                    route='stand -> trot -> turn 180 degrees -> forward only -> stop/hold',
                    target_x=min(r['pose'][0] for r in records)-.65,
                    geometry_note='Test copy places every named barrier on z=0; source SDF unchanged.',
                    controlled_reveal_height_cm=reveal_height,
                    isolated_reveal=isolate_reveal,
                    controlled_reveal_min_phase=reveal_phase if reveal_height else None,
                    status='prepared; no simulation result')
    (output/'protocol.json').write_text(json.dumps(manifest, indent=2)+'\n')
    return destination, manifest


# 函数功能：比较控制器源文件与已安装库时间，发现库过期时拒绝运行并提示显式构建。
def require_fresh_library(ws):
    library = ws/'install/ocs2_quadruped_controller/lib/ocs2_quadruped_controller/libocs2_quadruped_controller.so'
    root = ws/'src/quadruped_ros2_control/controllers/ocs2_quadruped_controller'
    mpc = ws/'src/ocs2_ros2/mpc/ocs2_mpc'
    sources = [path for package in (root, mpc) for folder in ('src', 'include')
               for extension in ('*.cpp', '*.h') for path in (package/folder).rglob(extension)]
    if not library.exists() or max(p.stat().st_mtime for p in sources) > library.stat().st_mtime:
        raise RuntimeError('Controller/MRT sources are newer than the installed library. Build explicitly before --run.')
    return dict(library=str(library.resolve()), sha256=hashlib.sha256(library.read_bytes()).hexdigest(),
                source_sha256={str(p.relative_to(ws)):hashlib.sha256(p.read_bytes()).hexdigest()
                               for p in sorted(sources)})


# 函数功能：确认当前 ROS 环境能找到本工作空间已安装的控制器包，避免运行错误 overlay。
def require_ros_overlay(ws):
    package = 'ocs2_quadruped_controller'
    marker = Path('share/ament_index/resource_index/packages')/package
    prefixes = (Path(value) for value in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if value)
    prefix = next((path for path in prefixes if (path/marker).is_file()), None)
    if prefix is None or prefix.resolve() != (ws/'install'/package).resolve():
        raise RuntimeError('Load /opt/ros/humble/setup.bash and this workspace install/setup.bash '
                           'before --run. The active ROS package must match the audited library.')


# 函数功能：准备验收世界与协议；显式要求运行时核对已安装库和 ROS 环境，再启动采集及审计。
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--run', action='store_true')
    parser.add_argument('--trials', type=int, default=3)
    parser.add_argument('--domain', type=int, default=181)
    parser.add_argument('--reveal-height', type=int, choices=(2, 4, 6, 8, 10),
                        help='Controlled world-truth map reveal during a crossing swing')
    parser.add_argument('--isolate-reveal', action='store_true',
                        help='Keep just the selected route barrier in a separate mechanism test')
    parser.add_argument('--reveal-phase', type=float, default=.10,
                        help='Earliest fraction of the executing swing to release the map')
    parser.add_argument('--reveal-min-lead', type=float, default=0.,
                        help='Minimum time before the active spline first intersects the obstacle')
    parser.add_argument('--spawn-x', type=float, default=0.,
                        help='Initial x offset in metres for repeatable crossing phase variations')
    parser.add_argument('--planning-budgets-ms', nargs=2, type=float, metavar=('SOLVE', 'CERTIFY'),
                        help='Override solve and certification time reservations for paired Gazebo trials')
    parser.add_argument('--real-time-factor', type=float,
                        help='Cap Gazebo wall-clock rate for loaded hosts. Simulated speed and step size are unchanged.')
    parser.add_argument('--record-replan-qp', action='store_true',
                        help='Save the first rejected linear QP in each trial for offline feasibility analysis')
    parser.add_argument('--nominal-swing-height', type=float,
                        help='Flat-ground swing height in an isolated collision-trigger stress trial [m]')
    args = parser.parse_args()
    if args.trials < 1 or not 0 <= args.domain <= 230:
        parser.error('Invalid trials/domain')
    if args.isolate_reveal and args.reveal_height is None:
        parser.error('--isolate-reveal requires --reveal-height')
    if not 0 < args.reveal_phase < 1:
        parser.error('--reveal-phase must be strictly between 0 and 1')
    if not 0 <= args.reveal_min_lead < .4 or not math.isfinite(args.spawn_x) or abs(args.spawn_x) > .15:
        parser.error('Invalid reveal lead time or spawn offset')
    if args.planning_budgets_ms is not None and not all(0 < value <= 60 for value in args.planning_budgets_ms):
        parser.error('--planning-budgets-ms values must be in (0,60]')
    if args.nominal_swing_height is not None and (not args.isolate_reveal or not .03 <= args.nominal_swing_height <= .12):
        parser.error('--nominal-swing-height requires --isolate-reveal and must be in [.03,.12]')
    if args.real_time_factor is not None and not .25 <= args.real_time_factor <= 1.0:
        parser.error('--real-time-factor must be in [0.25,1]')
    ws = next(p for p in Path(__file__).resolve().parents if (p/'src/quadruped_ros2_control/controllers').is_dir())
    description = ws/'src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2'
    world = ws/'src/quadruped_ros2_control/libraries/gz_quadruped_playground/worlds/stair10cm.sdf'
    if args.run:
        require_ros_overlay(ws)
    binary = require_fresh_library(ws) if args.run else None
    destination, protocol = prepare(world, args.output.resolve(), description/'reference.info',
                                    args.reveal_height, args.reveal_phase, args.real_time_factor,
                                    args.isolate_reveal)
    protocol.update(spawn_x_m=args.spawn_x, minimum_collision_lead_s=args.reveal_min_lead,
                    planning_budget_override_ms=args.planning_budgets_ms, record_replan_qp=args.record_replan_qp,
                    nominal_swing_height_override_m=args.nominal_swing_height)
    (args.output/'protocol.json').write_text(json.dumps(protocol, indent=2)+'\n')
    if not args.run:
        print(json.dumps(protocol, indent=2))
        return
    (args.output/'binary.json').write_text(json.dumps(binary, indent=2)+'\n')
    trial = ws/'src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test/run_trial.py'
    results = []
    for repeat in range(args.trials):
        prefix = args.output.resolve()/f'route_{repeat:03d}'
        env = dict(os.environ, FIXED_TOUCHDOWN_EXPORT=str(prefix.with_suffix('.wbc.jsonl')),
                   OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
        if args.record_replan_qp:
            env['FIXED_TOUCHDOWN_REPLAN_QP'] = str(prefix.with_suffix('.replan_qp.csv'))
        command = [sys.executable, str(trial), '--scenario', 'obstacle', '--world', str(destination),
                   '--output', str(prefix), '--domain', str(args.domain), '--seed', str(20261121+repeat),
                   '--x', str(args.spawn_x),
                   '--speed', str(protocol['normalized_forward']), '--constant-forward-speed',
                   '--target', str(protocol['target_x']), '--sim-seconds', '100', '--hold-seconds', '3',
                   '--safety-filter', 'full', '--online-replan', 'on']
        if args.planning_budgets_ms is not None:
            command += ['--planning-budgets-ms', *map(str, args.planning_budgets_ms)]
        if args.nominal_swing_height is not None:
            command += ['--nominal-swing-height', str(args.nominal_swing_height)]
        if args.reveal_height:
            obstacle = next(r for r in protocol['obstacles'] if round(100*r['top_m']) == args.reveal_height)
            command += ['--controlled-reveal', '--controlled-map-source', 'world-truth',
                        '--reveal-at-x', str(obstacle['pose'][0]+.50), '--reveal-phase', str(args.reveal_phase),
                        '--reveal-min-lead', str(args.reveal_min_lead),
                        '--reveal-require-crossing',
                        '--reveal-require-compatible-target']
        code = subprocess.run(command, cwd=ws, env=env).returncode
        results.append(dict(trial=repeat, exit_code=code, prefix=str(prefix)))
        (args.output/'runs.json').write_text(json.dumps(results, indent=2)+'\n')
    # Route completion is only one acceptance gate. Geometry, actual commits,
    # fixed terminal states and full HOCBF/tube status require the saved audit.
    print('Collected routes; inspect every raw failure and the independent geometry audit.')
    if any(r['exit_code'] for r in results):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
