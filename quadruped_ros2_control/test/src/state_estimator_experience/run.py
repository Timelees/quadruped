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

from paired_run import ROUTES
from metrics import export_raw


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


def overlay(root):
    package = 'cyberdog_description'
    share = root/'share'
    marker = share/'ament_index/resource_index/packages'/package
    marker.parent.mkdir(parents=True)
    marker.touch()
    dest = share/package
    dest.mkdir()
    for item in Path(get_package_share_directory(package)).iterdir():
        if item.name in ('config', 'xacro'):
            shutil.copytree(item, dest/item.name)
        else:
            (dest/item.name).symlink_to(item)
    for name, pattern, value in [
        ('gazebo.yaml', r'(?m)^(\s*estimator_type:\s*).*$', '"error_state_kalman"'),
        ('ocs2/task.info', r'(?m)^(\s*useSTA\s+)\w+', 'false'),
        ('ocs2/task.info', r'(?m)^(\s*compareEstimators\s+)\w+', 'true'),
    ]:
        path = dest/'config'/name
        data, n = re.subn(pattern, lambda m: m[1]+value, path.read_text())
        if n != 1:
            raise ValueError(path)
        path.write_text(data)
    os.environ['AMENT_PREFIX_PATH'] = str(root)+':'+os.environ['AMENT_PREFIX_PATH']


def collect(proc, route, file):
    rclpy.init()
    node = rclpy.create_node('flat_trial')
    pub = node.create_publisher(Inputs, '/control_input', 10)
    gt, est, variants = {}, {}, {}

    def record_variants(m):
        if len(m.data) != 73 or m.data[2] != 54:
            raise ValueError('Expected v54 comparison packet')
        variants[int(m.data[0])*10**9+int(m.data[1])] = np.asarray(m.data[2:])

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
            if not gt or not est or not variants or not pub.get_subscription_count():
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
                keys = sorted(gt.keys() & est.keys() & variants.keys())
                packet = np.stack([variants[k] for k in keys])
                np.save(file.with_suffix('.eight.npy'), packet)
                rows = np.array([[(k-start)*1e-9-6,*gt[k],*est[k]] for k in keys])
                np.save(file, rows)
                export_raw(file.parent.parent, rows, packet)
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
    parser.add_argument('route', choices=ROUTES)
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--seed', type=int, required=True)
    a = parser.parse_args()
    route = a.route
    root = a.out.resolve()/'compare'
    domain = str(a.domain)
    os.environ.update(ROS_DOMAIN_ID=domain, GZ_PARTITION='flat_'+domain,
                      IGN_PARTITION='flat_'+domain, ROS_LOG_DIR=str(root/'logs'))
    overlay(root)
    yaml = root/'share/cyberdog_description/config/gazebo.yaml'
    data = yaml.read_text()
    if 'synchronous_simulation_mpc:' in data:
        raise ValueError('Check existing synchronous MPC setting')
    data,n = re.subn(r'(?m)^( +)estimator_type:',r'\1synchronous_simulation_mpc: true\n\1estimator_type:',data)
    if n!=1:
        raise ValueError(yaml)
    yaml.write_text(data)
    world = stress.prepare(root, route) if route in (*stress.CASES, 'slippery') else 'default'
    (root/'seed.txt').write_text(str(a.seed))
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
