"""Headless Gazebo flat trials. Run from a sourced ROS workspace."""
import argparse
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from control_input_msgs.msg import Inputs
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
import stress

ROUTES = dict(straight=(40, 17), left=(35, 10), right=(30, 10),
              circle=(42, 5*math.pi), curve=(100, 33))
MODES = ['kf', 'eskf', 'sta', 'compare', *'BCDEFG']


def command(route, t):
    duration, length = ROUTES[route]
    w = 0.
    if route in ('left', 'right') and abs(t-duration/2) < 5:
        w = math.radians(115 if route == 'left' else -70)/10
    elif route == 'circle':
        w = 2*math.pi/duration
    elif route == 'curve':
        w = .6*(6*math.pi/duration)*math.sin(6*math.pi*t/duration)
    return length/duration, w


def overlay(root, mode, case=None):
    package = 'cyberdog_description'
    share = root/'share'
    marker = share/'ament_index/resource_index/packages'/package
    marker.parent.mkdir(parents=True)
    marker.touch()
    dest = share/package
    dest.mkdir()
    for item in Path(get_package_share_directory(package)).iterdir():
        if item.name == 'config' or (item.name == 'xacro' and case in ('imu','payload')):
            shutil.copytree(item, dest/item.name)
        else:
            (dest/item.name).symlink_to(item)
    for name, pattern, value in [
        ('gazebo.yaml', r'(?m)^(\s*estimator_type:\s*).*$', '"linear_kalman"' if mode == 'kf' else '"error_state_kalman"'),
        ('ocs2/task.info', r'(?m)^(\s*useSTA\s+)\w+', str(mode not in ('eskf','kf','compare')).lower()),
        ('ocs2/task.info', r'(?m)^(\s*compareEstimators\s+)\w+', str(mode == 'compare').lower()),
        ('ocs2/task.info', r'(?m)^(\s*variant\s+)\w+', mode if mode in 'BCDEFG' else 'B')
    ]:
        path = dest/'config'/name
        data, n = re.subn(pattern, lambda m: m[1]+value, path.read_text())
        if n != 1:
            raise ValueError(path)
        path.write_text(data)
    os.environ['AMENT_PREFIX_PATH'] = str(root)+':'+os.environ['AMENT_PREFIX_PATH']


def scale_noise(config, group, scale):
    if scale == 1.0:
        return
    keys = {
        'kf_q': ('imuProcessNoisePosition', 'imuProcessNoiseVelocity', 'footProcessNoisePosition'),
        'kf_r': ('footSensorNoisePosition', 'footSensorNoiseVelocity', 'footHeightSensorNoise'),
        'eskf_q': ('ProcessNoiseAcceleration', 'ProcessNoiseGyroscope', 'ProcessNoiseFootPosition',
                   'ProcessNoiseBiasAcceleration', 'ProcessNoiseBiasGyroscope'),
        'eskf_r': ('MeasurementNoiseFootVelocity', 'MeasurementNoiseFootPosition',
                   'MeasurementNoiseFootHeight', 'MeasurementNoiseEncoder',
                   'MeasurementNoiseAttitude', 'MeasurementNoiseAttitudeYaw'),
    }[group]
    text = config.read_text()
    for key in keys:
        pattern = rf'(?m)^(\s*{key}\s+)([-+0-9.eE]+)'
        text, count = re.subn(pattern,
            lambda m: m[1] + f'{float(m[2])*scale:.12g}', text)
        if count != 1:
            raise ValueError(f'Expected one {key} parameter, found {count}')
    config.write_text(text)


def collect(proc, route, file):
    rclpy.init()
    node = rclpy.create_node('flat_trial')
    pub = node.create_publisher(Inputs, '/control_input', 10)
    gt, est, variants = {}, {}, {}
    joints, diagnostics = {}, []
    if route in ('slippery', 'friction'):
        from sensor_msgs.msg import JointState

        def record_joints(msg):
            stamp = msg.header.stamp
            pos = dict(zip(msg.name, msg.position))
            joints[stamp.sec*10**9 + stamp.nanosec] = [
                pos[f'{leg}_{joint}_joint'] for leg in ('FL','FR','RL','RR')
                for joint in ('hip','thigh','calf')]

        node.create_subscription(JointState, '/joint_states', record_joints, 100)
        node.create_subscription(Float64MultiArray, '/wbc_diagnostics',
                                 lambda m: diagnostics.append(m.data), 100)
    compare = file.parent.name == 'compare'

    def record_variants(m):
        # KF pose, then six blocks of (pose, acceleration, NIS, gain, slip, consistency, wrench, gate)
        if len(m.data) not in (135,78,97,107,105,148,169,180,225,165):
            raise ValueError('Unexpected comparison packet')
        variants[int(m.data[0])*10**9+int(m.data[1])] = np.asarray(m.data[2:])

    if compare:
        node.create_subscription(Float64MultiArray, '/estimator_comparison', record_variants, 100)

    def record(m, data):
        stamp = m.header.stamp
        p, q = m.pose.pose.position, m.pose.pose.orientation
        data[stamp.sec*10**9+stamp.nanosec] = (p.x,p.y,p.z,q.x,q.y,q.z,q.w)

    node.create_subscription(Odometry, '/Ground_Truth', lambda m: record(m, gt), 100)
    node.create_subscription(Odometry, '/odom', lambda m: record(m, est), 100)
    pulse = stress.Pulse(file.with_suffix('.pulse')) if route=='push' else None
    start = last = None
    checked_truth = False
    deadline = time.monotonic()+90
    try:
        while proc.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if not gt or not est or (compare and not variants) or not pub.get_subscription_count():
                continue
            now = min(next(reversed(gt)), next(reversed(est)))
            if start is None:
                start = now
            if last is not None and now-last < 10000000:
                continue
            last = now
            deadline = time.monotonic()+25
            t = (now-start)*1e-9-6
            if t >= 0 and not checked_truth:
                endpoints = node.get_subscriptions_info_by_topic('/Ground_Truth')
                subscribers = sorted(info.node_name for info in endpoints)
                file.with_suffix('.subscribers').write_text('\n'.join(subscribers)+'\n')
                if 'ocs2_quadruped_controller' in subscribers:
                    raise RuntimeError('Controller subscribes to evaluation ground truth')
                checked_truth = True
            if pulse:
                pulse.step(t)
            m = Inputs()
            m.command = 2 if t < -3 else 3 if t < 0 else 0
            if 0 <= t < ROUTES[route][0]:
                v, w = command(route, t)
                m.ly, m.rx = v/.35, -w/1.57
            pub.publish(m)
            if t > ROUTES[route][0]+.2:
                keys = sorted(gt.keys() & est.keys())
                if compare:
                    keys = [k for k in keys if k in variants]
                    if not keys:
                        raise RuntimeError('No shared stamps')
                    packet = np.stack([variants[k] for k in keys])
                    if packet.shape[1] == 146 and np.all(packet[:,0] == 36):
                        np.save(file.with_suffix('.runtime.npy'),packet[:,133:])
                        packet = packet[:,:133]
                    if packet.shape[1] == 133:
                        np.save(file.with_suffix('.unified.npy'),packet)
                    elif packet.shape[1] == 105:
                        np.save(file.with_suffix('.paper.npy'),packet)
                    elif packet.shape[1] in (76,95):
                        np.save(file.with_suffix('.switch.npy'),packet)
                    else:
                        np.save(file.with_suffix('.variants.npy'),packet[:,:103])
                    if packet.shape[1] in (223,163):
                        np.save(file.with_suffix('.motion.npy'),packet[:,103:])
                    if packet.shape[1] == 167:
                        np.save(file.with_suffix('.impact.npy'),packet[:,103:])
                    if packet.shape[1] == 178:
                        np.save(file.with_suffix('.legacy.npy'),packet[:,135:167])
                        packet = np.column_stack([packet[:,:135],packet[:,167:]])
                    if packet.shape[1] == 146:
                        # Fixed floor A/F blocks, fixed KF pose and adaptive A support heights.
                        np.save(file.with_suffix('.height.npy'),packet[:,103:])
                rows = [[(k-start)*1e-9-6,*gt[k],*est[k]] for k in keys]
                if joints:
                    np.save(file.with_suffix('.joints.npy'),
                            [[(k-start)*1e-9-6, *joints[k]] for k in sorted(joints)])
                    np.save(file.with_suffix('.wbc.npy'), diagnostics)
                    file.with_suffix('.start').write_text(str(start))
                np.save(file, rows)
                print(file, len(rows), rows[-1], flush=True)
                return
        raise RuntimeError((route, proc.poll(), len(gt), len(est), last))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def stop_group(proc):
    # gz may leave a server in the same session after the launch parent exits.
    for sig, grace in [(signal.SIGINT, 10), (signal.SIGTERM, 2), (signal.SIGKILL, 1)]:
        try:
            os.killpg(proc.pid, sig)
            until = time.monotonic()+grace
            while time.monotonic() < until:
                proc.poll()
                os.killpg(proc.pid, 0)
                time.sleep(.1)
        except ProcessLookupError:
            break
    proc.wait(timeout=3)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out', type=Path)
    parser.add_argument('mode', choices=MODES)
    parser.add_argument('--routes', nargs='+', choices=ROUTES, default=list(ROUTES))
    parser.add_argument('--domain', type=int, default=81)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--sync-mpc',action='store_true',help='isolated simulation-time MPC scheduling')
    parser.add_argument('--paper-routes', action='store_true',help='15 m straight and 30 m sinusoidal course')
    parser.add_argument('--slow-straight', action='store_true', help='17 m over 60 s')
    parser.add_argument('--terrain', choices=('state','legacy','fixed','follow','impact','adaptive'),
                        help='ESKF height model override in the temporary config')
    comparison = parser.add_mutually_exclusive_group()
    comparison.add_argument('--compare-unified',action='store_true')
    comparison.add_argument('--unified',choices=['enhanced_eskf','invariant_ekf','iterated_ekf','ukf','eskf_mean','opeskf'])
    comparison.add_argument('--compare-paper', action='store_true')
    comparison.add_argument('--transition',type=int,choices=range(6),
                             help='Gazebo F31 support transition mode, compare or F')
    comparison.add_argument('--compare-height', action='store_true')
    comparison.add_argument('--compare-adaptive',action='store_true')
    comparison.add_argument('--compare-motion', action='store_true')
    parser.add_argument('--motion', type=int, choices=[*range(24),31], default=None)
    comparison.add_argument('--compare-impact', action='store_true')
    parser.add_argument('--no-landing-brake', action='store_true', help='disable blind swing deceleration in the overlay')
    parser.add_argument('--stress', choices=(*stress.CASES,"slippery"))
    parser.add_argument('--foot-velocity-sigma', type=float)
    parser.add_argument('--kf-q-scale', type=float, default=1.0)
    parser.add_argument('--kf-r-scale', type=float, default=1.0)
    parser.add_argument('--eskf-q-scale', type=float, default=1.0)
    parser.add_argument('--eskf-r-scale', type=float, default=1.0)
    a = parser.parse_args()
    if a.unified and a.mode not in ('eskf','sta'):
        parser.error('Use eskf or sta with --unified TYPE')
    if a.compare_unified and not a.sync_mpc:
        parser.error('--compare-unified requires --sync-mpc')
    if a.compare_paper or a.compare_unified or a.unified:
        if (not a.unified and a.mode!='compare') or a.terrain!='state' or a.slow_straight or a.motion is not None:
            parser.error('Use --terrain state and paper speeds without --motion. Paired trials require compare')
        ROUTES.update(straight=(35,15), curve=(90,30))
    if a.stress:
        a.routes = [a.stress]
        ROUTES[a.stress] = (40,16) if a.stress=="slippery" else (16,5.6)
    if a.paper_routes:
        ROUTES.update(straight=(35,15), curve=(90,30))
    if a.slow_straight:
        ROUTES['straight'] = (60,17)
    root = a.out.resolve()/a.mode
    domain = str(a.domain+MODES.index(a.mode))
    os.environ.update(ROS_DOMAIN_ID=domain, GZ_PARTITION='flat_'+domain,
                      IGN_PARTITION='flat_'+domain, ROS_LOG_DIR=str(root/'logs'))
    overlay(root, a.mode, a.stress)
    if a.sync_mpc:
        yaml = root/'share/cyberdog_description/config/gazebo.yaml'
        data = yaml.read_text()
        if 'synchronous_simulation_mpc:' in data:
            raise ValueError('Check existing synchronous MPC setting')
        data,n = re.subn(r'(?m)^( +)estimator_type:',r'\1synchronous_simulation_mpc: true\n\1estimator_type:',data)
        if n!=1:
            raise ValueError(yaml)
        yaml.write_text(data)
    if a.terrain:
        if a.compare_height and a.terrain=='fixed':
            parser.error('Use state or legacy for height comparison')
        config = root/'share/cyberdog_description/config/ocs2/task.info'
        txt = config.read_text()
        for key,value in [('estimateTerrain',a.terrain not in ('fixed','legacy')),
                          ('localHeight',a.terrain=='legacy'),
                          ('followSupport',a.terrain in ('follow','adaptive')),
                          ('robustTouchdown',a.terrain in ('impact','adaptive'))]:
            txt,n = re.subn(rf'(?m)^( +{key} +)(?:true|false)',lambda m:m[1]+str(value).lower(),txt)
            if n != 1:
                raise ValueError(key)
        config.write_text(txt)
    if a.compare_paper or a.compare_unified or a.unified:
        txt,n = re.subn(r'(?m)^( +contactProcessNoise +)[0-9.]+',r'\g<1>0.48',config.read_text())
        if n!=1 or 'compareTransition false' not in txt:
            raise ValueError(config)
        if a.unified:
            yaml = root/'share/cyberdog_description/config/gazebo.yaml'
            yaml.write_text(yaml.read_text().replace('"error_state_kalman"',f'"{a.unified}"'))
        else:
            key = 'compareUnified' if a.compare_unified else 'comparePaper'
            txt = txt.replace('compareTransition false', key+' true\n    compareTransition false')
        config.write_text(txt)
    if a.transition is not None:
        if a.mode not in ('compare','F') or a.terrain!='state' or a.motion is not None:
            parser.error('--transition needs compare or F with --terrain state')
        for key,value in [('supportTransition',str(a.transition)),('useSTA','true'),
                          ('variant','F'),('contactMotion','31'),
                          ('compareTransition',str(a.mode=='compare').lower())]:
            txt,n = re.subn(rf'(?m)^( +{key} +)\w+',lambda m:m[1]+value,txt)
            if n!=1:
                raise ValueError(key)
        config.write_text(txt)
    if a.compare_adaptive or a.compare_motion or a.motion is not None:
        compare = a.compare_adaptive or a.compare_motion
        if a.terrain!='state' or a.mode!=('compare' if compare else 'F') or (compare and a.motion is not None):
            parser.error('Use compare --compare-motion/--compare-adaptive or F --motion N with --terrain state')
        for key,value in [('contactMotion',str(a.motion or 0)),
                          ('compareAdaptive',str(a.compare_adaptive).lower()),
                          ('compareMotion',str(a.compare_motion).lower())]:
            txt,n = re.subn(rf'(?m)^( +{key} +)(?:true|false|\d+)',lambda m:m[1]+value,txt)
            if n!=1:
                raise ValueError(key)
        config.write_text(txt)
    if a.compare_impact:
        if a.mode!='compare' or a.terrain not in ('state','impact'):
            parser.error('--compare-impact needs compare with --terrain state or impact')
        config = root/'share/cyberdog_description/config/ocs2/task.info'
        txt,n = re.subn(r'(?m)^( +compareImpact +)false',r'\g<1>true',config.read_text())
        if n != 1:
            raise ValueError(config)
        config.write_text(txt)
    if a.compare_height:
        if a.mode != 'compare':
            parser.error('--compare-height requires compare')
        config = root/'share/cyberdog_description/config/ocs2/task.info'
        txt,n = re.subn(r'(?m)^( +compareHeight +)false',r'\g<1>true',config.read_text())
        if n != 1:
            raise ValueError(config)
        txt,count = re.subn(r"(?m)^( +localHeight +)(?:false|true)",r"\g<1>true",txt)
        if count != 1:
            raise ValueError(config)
        config.write_text(txt)
    for group, scale in [('kf_q', a.kf_q_scale), ('kf_r', a.kf_r_scale),
                         ('eskf_q', a.eskf_q_scale), ('eskf_r', a.eskf_r_scale)]:
        if not math.isfinite(scale) or scale <= 0.0:
            raise ValueError(f'{group} scale must be positive')
        scale_noise(root/'share/cyberdog_description/config/ocs2/task.info', group, scale)
    if a.foot_velocity_sigma is not None:
        if not math.isfinite(a.foot_velocity_sigma) or a.foot_velocity_sigma <= 0:
            raise ValueError("Invalid velocity noise")
        path = root/"share/cyberdog_description/config/ocs2/task.info"
        txt, n = re.subn(r"(?m)^( +MeasurementNoiseFootVelocity +)[0-9.eE+-]+",
                         lambda m: m[1]+str(a.foot_velocity_sigma), path.read_text())
        if n != 1:
            raise ValueError(path)
        path.write_text(txt)
    if a.no_landing_brake:
        config = root/'share/cyberdog_description/config/ocs2/task.info'
        txt, n = re.subn(r'(?m)^( +landingWindow +)[0-9.]+', lambda m: m[1]+'0', config.read_text())
        if n != 1:
            raise ValueError('Expected one landingWindow in task.info')
        config.write_text(txt)
    world = stress.prepare(root, a.stress) if a.stress else "default"
    (root/'seed.txt').write_text(str(a.seed))
    for route in a.routes:
        (root/(route+'.duration')).write_text(str(ROUTES[route][0]))
        with (root/(route+'.log')).open('w') as log:
            proc = subprocess.Popen(['ros2','launch','ocs2_quadruped_controller','gazebo.launch.py',
                                     f'world:={world}','gui:=false','rviz:=false',f'seed:={a.seed}'],
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                collect(proc, route, root/(route+'.npy'))
            finally:
                stop_group(proc)


if __name__ == '__main__':
    main()
