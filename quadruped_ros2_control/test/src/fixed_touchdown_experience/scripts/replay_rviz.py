#!/usr/bin/env python3
# 文件功能：在 RViz 回放已记录的离线换轨轨迹，展示障碍、足球和新旧参考。
# 输入输出：输入 --events 机制事件文件；发布 Marker 可视化，不产生 Gazebo 整机执行证据。
"""Animate a recorded offline mechanism event in RViz, without rerunning the solver."""
import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
from scipy.interpolate import BSpline


# 函数功能：按高度及索引选择记录的离线事件，检查数据标签，防止将实际执行数据误标为离线回放。
def load_event(path, height, index):
    with Path(path).open() as stream:
        events = [json.loads(line) for line in stream if line.strip()]
    events = [e for e in events if math.isclose(e['height'], height, abs_tol=1e-6)]
    if not 0 <= index < len(events):
        raise ValueError(f'Height {height:g} m has {len(events)} events; index {index} unavailable')
    event = events[index]
    if event.get('physical_commit') or event.get('evidence') != 'production_algorithm_offline':
        raise ValueError('This viewer requires an explicitly labelled offline mechanism event')
    for key in ('old', 'new'):
        value = event[key]
        if not np.isfinite(value['knots']).all() or not np.isfinite(value['controls']).all():
            raise ValueError('Non-finite spline data')
    if not event['start'] <= event['reveal'] <= event['now'] < event['end']:
        raise ValueError('Invalid discovery/activation/touchdown order')
    return event


# 函数功能：在激活前求旧参考、激活后求新参考，返回回放时刻的足端位置。
def sample(event, timestamp):
    key = 'new' if timestamp >= event['now'] else 'old'
    value = event[key]
    return BSpline(value['knots'], value['controls'], 5)(timestamp)


# 函数功能：选择离线记录，初始化 ROS 标记发布与回放定时器，可选启动 RViz 并在退出时清理。
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--events', type=Path, required=True, help='mechanism_events.jsonl from the experiment')
    parser.add_argument('--height', type=float, default=.12, help='Obstacle height in metres')
    parser.add_argument('--index', type=int, default=0, help='Zero-based event index within this height; no outcome selection')
    parser.add_argument('--speed', type=float, default=.05, help='Playback simulation seconds per wall second')
    parser.add_argument('--cycles', type=int, default=0, help='0 repeats until Ctrl+C')
    parser.add_argument('--rviz', action='store_true', help='Open the supplied RViz configuration')
    args = parser.parse_args()
    if not math.isfinite(args.speed) or args.speed <= 0 or args.cycles < 0:
        parser.error('speed must be positive and finite; cycles must be nonnegative')
    try:
        event = load_event(args.events, args.height, args.index)
    except (ValueError, OSError, KeyError) as error:
        parser.error(str(error))

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init()
    node = rclpy.create_node('fixed_touchdown_replay')
    publisher = node.create_publisher(MarkerArray, '/fixed_touchdown/replay',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    rviz = None
    if args.rviz:
        config = Path(__file__).resolve().parents[1]/'config/replay.rviz'
        if not config.exists():
            from ament_index_python.packages import get_package_share_directory
            config = Path(get_package_share_directory('fixed_touchdown_experience'))/'config/replay.rviz'
        rviz = subprocess.Popen(['rviz2', '-d', str(config)], start_new_session=True)
    splines = {key: BSpline(event[key]['knots'], event[key]['controls'], 5) for key in ('old', 'new')}
    times = np.linspace(event['start'], event['end'], 401)
    old = splines['old'](times)
    active = times >= event['now']
    updated = old.copy()
    updated[active] = splines['new'](times[active])
    # Spline points are contact references. Only the animated sphere is shifted
    # by its radius to obtain the physical sphere centre, as in the controller.
    radius = event['certificate']['foot_radius']
    started = time.monotonic()
    period = (event['end']-event['start'])/args.speed + 2.0
    node.get_logger().info(f'OFFLINE REPLAY: {args.events}, height={args.height:g}, event={args.index}; Ctrl+C stops')

    # 函数功能：根据回放时钟更新时间、轨迹与足球标记并发布，可按配置循环回放。
    def publish():
        elapsed = time.monotonic()-started
        if args.cycles and elapsed >= args.cycles*period:
            return
        t = min(event['end'], event['start'] + (elapsed % period)*args.speed)
        markers = []

        # 函数功能：构造指定命名空间、类型和颜色的基础 RViz Marker。
        def marker(name, kind, color):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = node.get_clock().now().to_msg()
            m.ns = name
            m.id = 0
            m.type = kind
            m.action = Marker.ADD
            m.pose.orientation.w = 1.
            m.color.r, m.color.g, m.color.b, m.color.a = color
            markers.append(m)
            return m

        # 函数功能：将点列转换为轨迹线标记，按配置显示实线或分段虚线。
        def line(name, points, color, dashed=False):
            m = marker(name, Marker.LINE_LIST if dashed else Marker.LINE_STRIP, color)
            m.scale.x = .0015
            p = points
            if dashed:
                p = [v for i in range(0, len(points)-3, 8) for v in (points[i], points[i+3])]
            m.points = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2])) for v in p]

        line('Original reference (blue dashed)', old, (.12, .45, .8, 1.), True)
        # Keep hidden geometry out of the visible pre-discovery stage.
        obstacle = marker('Obstacle revealed', Marker.CUBE, (.45, .45, .48, .8))
        obstacle.pose.position.x = event['centre']
        obstacle.pose.position.z = event['height']/2
        obstacle.scale.x, obstacle.scale.y, obstacle.scale.z = .03, 1., event['height']
        if t < event['reveal']:
            obstacle.action = Marker.DELETE
        new = marker('Updated reference (orange)', Marker.LINE_STRIP, (1., .45, .05, 1.))
        new.scale.x = .002
        new.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in updated]
        if t < event['now']:
            new.action = Marker.DELETE
        for name, stamp, color in [('Discovery', event['reveal'], (.1,.6,.8,1.)),
                                    ('Activation', event['now'], (.1,.65,.4,1.))]:
            p = splines['old'](stamp)
            m = marker(name, Marker.SPHERE, color)
            m.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            m.scale.x = m.scale.y = m.scale.z = .006
            if t < stamp:
                m.action = Marker.DELETE
        p = sample(event, t) + [0, 0, radius]
        sphere = marker('Animated nominal foot sphere', Marker.SPHERE, (.8,.15,.2,.9))
        sphere.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 2*radius
        trace_times = times[times <= t]
        trace = old[times <= t].copy()
        mask = trace_times >= event['now']
        trace[mask] = splines['new'](trace_times[mask])
        line('Traversed reference', trace, (.8,.15,.2,1.))
        stage = 'BEFORE DISCOVERY' if t < event['reveal'] else ('DISCOVERED' if t < event['now'] else 'UPDATED REFERENCE')
        label = marker('Experiment and legend', Marker.TEXT_VIEW_FACING, (.12,.12,.12,1.))
        label.pose.position = Point(x=.1, y=0., z=.32)
        label.scale.z = .015
        label.text = (f'OFFLINE DATA REPLAY | {100*args.height:.0f} cm | event {args.index}\n'
                      f'{stage} | t={t:.3f} s | touchdown={event["end"]:.3f} s\n'
                      'Blue dashed: old | Orange: updated | Red: nominal sphere\n'
                      'Recorded production algorithm; NOT Gazebo execution')
        publisher.publish(MarkerArray(markers=markers))

    node.create_timer(.033, publish)
    try:
        while rclpy.ok() and (not args.cycles or time.monotonic()-started < args.cycles*period):
            rclpy.spin_once(node, timeout_sec=.1)
            if rviz is not None and rviz.poll() is not None:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rviz is not None and rviz.poll() is None:
            rviz.send_signal(signal.SIGINT)
            try:
                rviz.wait(timeout=5)
            except subprocess.TimeoutExpired:
                rviz.kill()
                rviz.wait()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
