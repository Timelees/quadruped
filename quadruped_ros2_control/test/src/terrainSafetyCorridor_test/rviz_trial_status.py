#!/usr/bin/env python3
"""Read this trial's controller log and display its latest decision in RViz."""
import argparse
import json
from pathlib import Path
import re
import textwrap


def latest_status(line):
    if 'Swing replan applied leg=' in line:
        return 'APPLIED at control boundary', line.split('Swing replan applied', 1)[1].strip()
    if 'Swing replan leg=' in line:
        reason = re.search(r'outcome=(\d+) reason=(.*?) replan_ms=', line)
        if reason:
            return ('CANDIDATE ADMITTED (not yet applied)' if reason[1]=='1' else 'REPLAN REJECTED', reason[2])
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log', type=Path, required=True)
    parser.add_argument('--manifest', type=Path, required=True)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from visualization_msgs.msg import Marker, MarkerArray
    from rclpy.qos import QoSProfile, DurabilityPolicy
    rclpy.init()
    node = rclpy.create_node('trial_rviz_status')
    pub = node.create_publisher(MarkerArray, '/fixed_touchdown/trial_status',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    stream = args.log.open(errors='replace')
    status = ('WAITING FOR ONLINE DECISIONS', 'No logged online decision yet; future swing planning may still be active')
    tail = ''

    def update():
        nonlocal status, tail
        tail += stream.read()
        lines = tail.split('\n')
        tail = lines.pop()
        for line in lines:
            result = latest_status(line)
            if result:
                status = result
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = node.get_clock().now().to_msg()
        m.ns = 'Live experiment status'
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.pose.orientation.w = 1.
        obstacle = manifest.get('trial.obstacle')
        spawn = manifest.get('trial.spawn', {})
        pose = obstacle['pose'] if obstacle else [spawn.get('x', 0.), spawn.get('y', 0.)]
        m.pose.position.x, m.pose.position.y, m.pose.position.z = pose[0], pose[1], .65
        m.scale.z = .045
        m.color.r, m.color.g, m.color.b, m.color.a = .05, .05, .05, 1.
        source = manifest['trial.reveal']['source'] if manifest['trial.reveal']['enabled'] else 'perception'
        detail = '\n'.join(textwrap.wrap(status[1], width=70))
        m.text = f'LIVE GAZEBO | map source: {source}\n{status[0]}\n{detail}'
        pub.publish(MarkerArray(markers=[m]))

    node.create_timer(.5, update)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stream.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
