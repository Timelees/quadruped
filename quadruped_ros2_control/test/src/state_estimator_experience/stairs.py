"""Isolated InEKF-MO stair simulation. Only the evaluation recorder uses truth."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np


def collect(folder, seed, speed, duration):
    import rclpy
    from nav_msgs.msg import Odometry
    from control_input_msgs.msg import Inputs
    from convex_plane_decomposition_msgs.msg import PlanarTerrain
    from tf2_msgs.msg import TFMessage

    folder.mkdir(parents=True, exist_ok=False)
    part = f'inekf_stairs_{os.getpid()}'
    os.environ.update(GZ_PARTITION=part, IGN_PARTITION=part, ROS_LOG_DIR=str(folder.resolve()/'ros'))
    if not os.environ.get('ROS_DOMAIN_ID'):
        raise RuntimeError('Set a dedicated ROS_DOMAIN_ID')
    rclpy.init()
    node = rclpy.create_node('stair_recorder')
    pub = node.create_publisher(Inputs, '/control_input', 10)
    streams = {name: {} for name in ('odom', 'pose', 'Ground_Truth', 'tf')}
    maps = []
    profiles = []
    evidence, wbc, returns = [], [], []
    from std_msgs.msg import Float64MultiArray
    from sensor_msgs.msg import PointCloud2
    from rclpy.qos import qos_profile_sensor_data

    def cloud(m):
        depth = np.ndarray((m.height,m.width),dtype='<f4',buffer=m.data,
                           offset=next(v.offset for v in m.fields if v.name=='z'),
                           strides=(m.row_step,m.point_step))
        returns.append((stamp(m.header),np.isfinite(depth).sum()))

    node.create_subscription(PointCloud2,'/d430/depth/points',cloud,qos_profile_sensor_data)
    node.create_subscription(Float64MultiArray,'/wbc_diagnostics',lambda m:wbc.append(m.data),100)

    def stamp(header):
        return header.stamp.sec*10**9 + header.stamp.nanosec

    def save(key, header, p, q):
        streams[key][stamp(header)] = (p.x,p.y,p.z,q.x,q.y,q.z,q.w)

    def transform(msg):
        for tr in msg.transforms:
            if tr.child_frame_id == 'base':
                assert tr.header.frame_id == 'odom'
                save('tf', tr.header, tr.transform.translation, tr.transform.rotation)

    def terrain(msg):
        g = msg.gridmap
        if 'elevation' in g.layers:
            # grid_map stores columns first, in decreasing y and x order.
            layer = g.data[g.layers.index('elevation')]
            ny, nx = [d.size for d in layer.layout.dim]
            z = np.asarray(layer.data).reshape(ny,nx)
            z = np.roll(z, (-g.outer_start_index,-g.inner_start_index), axis=(0,1))
            c = g.info.pose.position
            r = g.info.resolution
            profiles.append([stamp(g.header),c.x,c.y,r,*z[ny//2,::-1]])
            if 'elevation_certified' in g.layers:
                raw = np.asarray(g.data[g.layers.index('elevation_certified')].data).reshape(ny,nx)
                raw = np.roll(raw, (-g.outer_start_index,-g.inner_start_index),axis=(0,1))
                evidence.append([stamp(g.header),c.x,c.y,r,*raw[ny//2,::-1]])
        maps.append((stamp(g.header), len(msg.planar_regions), int('smooth_planar' in g.layers)))

    for key in ('odom','pose','Ground_Truth'):
        node.create_subscription(Odometry, '/'+key, lambda m,k=key: save(
            k,m.header,m.pose.pose.position,m.pose.pose.orientation), 500)
    node.create_subscription(TFMessage, '/tf', transform, 100)
    node.create_subscription(PlanarTerrain, '/planar_terrain', terrain, 2)
    command = ['ros2','launch','ocs2_quadruped_controller','gazebo.launch.py',
               'gui:=false','rviz:=false','world:=stair10cm',f'seed:={seed}']
    (folder/'trial.json').write_text(json.dumps(dict(command=command,speed=speed,duration=duration)))
    proc = subprocess.Popen(command, stdout=(folder/'launch.log').open('w'), stderr=subprocess.STDOUT,
                            start_new_session=True)
    start = last = None
    audit = {}
    deadline = time.monotonic()+90
    est = streams['odom']
    try:
        while proc.poll() is None and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            if not est or not pub.get_subscription_count():
                continue
            now = next(reversed(est))
            if start is None:
                start = now
            if last is not None and now-last < 10000000:
                continue
            deadline = time.monotonic()+35
            last = now
            t = (now-start)*1e-9-6
            if t >= -1 and not audit:
                for topic in ['/odom','/pose','/tf','/Ground_Truth','/planar_terrain','/elevation_map_raw','/d430/depth/points','/depth_camera/points']:
                    audit[topic] = {kind: sorted(i.node_name for i in fn(topic)) for kind,fn in
                                    [('pub',node.get_publishers_info_by_topic),
                                     ('sub',node.get_subscriptions_info_by_topic)]}
                (folder/'graph.json').write_text(json.dumps(audit,indent=2))
                assert audit['/Ground_Truth']['sub'] == [node.get_name()]
                for topic in ['/odom','/pose']:
                    assert audit[topic]['pub'] == ['ocs2_quadruped_controller']
                assert 'elevation_mapping' in audit['/pose']['sub']
                assert 'ocs2_quadruped_controller' in audit['/planar_terrain']['sub']
                assert maps and maps[-1][2]
            m = Inputs()
            m.command = 2 if t < -3 else 3 if t < 0 else 0
            if 0 <= t < duration:
                m.ly = speed
            pub.publish(m)
            if now//1000000000 != (now-10000000)//1000000000:
                print(round(t,2), np.round(est[now][:3],3), len(maps), flush=True)
            if t > 0 and 1-2*(est[now][3]**2+est[now][4]**2) < .5:
                print("Stopping on estimated tilt above 60 degrees",flush=True)
                pub.publish(Inputs())
                break
            if t > duration+1:
                break
        else:
            raise RuntimeError('Simulation stopped or stalled')
    finally:
        if start is not None:
            for k,stream in streams.items():
                np.savetxt(folder/(k+'.csv'), [[s,(s-start)*1e-9-6,*p] for s,p in stream.items()],
                           delimiter=',',header='stamp_ns,t_s,x,y,z,qx,qy,qz,qw',fmt=['%d']+['%.12g']*8)
            np.save(folder/'evidence.npy',np.asarray(evidence))
            np.save(folder/'wbc.npy',np.asarray(wbc))
            np.save(folder/'returns.npy',np.asarray(returns))
            np.save(folder/'profiles.npy', np.asarray(profiles))
            np.savetxt(folder/'maps.csv',maps,fmt='%d',delimiter=',',header='stamp_ns,regions,smooth_planar')
        # ROS launch may exit while a Gazebo grandchild still runs.
        # Only signal the isolated session created for this trial.
        for sig, grace in ((signal.SIGINT,12), (signal.SIGTERM,3), (signal.SIGKILL,1)):
            try:
                os.killpg(proc.pid, sig)
                until = time.monotonic()+grace
                while time.monotonic() < until:
                    proc.poll()
                    os.killpg(proc.pid, 0)
                    time.sleep(.1)
            except ProcessLookupError:
                break
        proc.wait(timeout=2)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('--seed',type=int,default=144)
    parser.add_argument('--speed',type=float,default=.4)
    parser.add_argument('--duration',type=float,default=32)
    args = parser.parse_args()
    collect(**vars(args))
