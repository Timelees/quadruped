#!/usr/bin/env python3
"""Audit all four actual calf boxes/knee spheres and foot crossings in Gazebo.

Uses model-relative link poses composed with the robot pose. This is a sampled
physical audit, separate from the planner's foot-hull certificate.
"""
import argparse
import csv
import itertools
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from analyze_true_geometry import rotation, signed_clearance, transform

LEGS = dict(LF='FL', RF='FR', LH='RL', RH='RR')


def box_overlap_depth(a, ra, ha, b, rb, hb):
    """Minimum normalized separating-axis overlap; <= 0 means disjoint."""
    axes = [*ra.T, *rb.T, *(np.cross(u, v) for u in ra.T for v in rb.T)]
    depth = np.inf
    for axis in axes:
        length = np.linalg.norm(axis)
        if length < 1e-10:
            continue
        axis = axis/length
        overlap = np.abs(axis @ ra) @ ha + np.abs(axis @ rb) @ hb - abs(axis @ (b-a))
        if overlap <= 0:
            return float(overlap)
        depth = min(depth, overlap)
    return float(depth)


def analyze(trial, description, include_stairs=False, stair_entry_crossings=False):
    prefix = trial.with_suffix('')
    properties = {p.get('name'): float(p.get('value')) for p in
                  ET.parse(description/'xacro/const.xacro').getroot()
                  if p.get('name') in ('knee_length', 'knee_width', 'knee_height', 'knee_rubber')}
    half = np.array([properties['knee_height'], properties['knee_width'], properties['knee_length']])/2
    # The box is symmetric under its URDF pi rotation about Y. The rubber
    # sphere's offset and radius are specified by leg.xacro, not the planner.
    rubber = ET.parse(description/'xacro/leg.xacro').getroot().find(
        ".//collision[@name='${name}_knee_rubber']")
    rubber_radius = float(rubber.find('geometry/sphere').get('radius'))
    rubber_offset = np.array([-properties['knee_rubber']/2, 0, -0.007])
    obstacles = {}
    for model in ET.parse(trial.with_suffix('.world.sdf')).getroot().findall('./world/model'):
        prefixes = ('thin_obstacle', 'stair_') if include_stairs else ('thin_obstacle',)
        if not model.get('name', '').startswith(prefixes):
            continue
        link = model.find('link')
        collision = link.find('collision')
        pose = transform(model) @ transform(link) @ transform(collision)
        size = np.array(list(map(float, collision.findtext('geometry/box/size').split())))/2
        obstacles[model.get('name')] = (pose[:3, 3], pose[:3, :3], size)
    if not obstacles:
        raise ValueError('No selected obstacle boxes in the recorded world')
    stats = {name: {leg: dict(box_overlaps=0, rubber_overlaps=0,
                             penetration_over_1mm=0, max_depth_mm=0., crossings=[],
                             first_overlap=None, last_overlap=None,
                             stance_overlap_samples=0, swing_overlap_samples=0)
                   for leg in LEGS} for name in obstacles}
    with prefix.with_name(prefix.name+'_wbc.csv').open() as stream:
        modes = [(float(row['ros_time']), int(float(row['mode']))) for row in csv.DictReader(stream)]
    mode_times = np.array([time for time, _ in modes])
    previous = {}
    complete_frames = 0
    missing_frames = 0
    with prefix.with_name(prefix.name+'_gz_poses.csv').open() as stream:
        for stamp, group in itertools.groupby(csv.DictReader(stream), key=lambda row: float(row['sim_time'])):
            poses = {row['name']: row for row in group}
            if stamp < 8:  # exclude spawning/stand-up
                continue
            required = ['robot']+[prefix+suffix for prefix in LEGS.values() for suffix in ('_foot', '_knee')]
            if any(name not in poses for name in required):
                missing_frames += 1
                continue
            complete_frames += 1
            mode_index = int(np.searchsorted(mode_times, stamp))
            mode = modes[min(mode_index, len(modes)-1)][1] if modes else None
            base = poses['robot']
            rb = rotation(np.array([float(base[k]) for k in ('qx', 'qy', 'qz', 'qw')]))
            pb = np.array([float(base[k]) for k in 'xyz'])
            for leg, link_prefix in LEGS.items():
                knee = poses[link_prefix+'_knee']
                rk = rb @ rotation(np.array([float(knee[k]) for k in ('qx', 'qy', 'qz', 'qw')]))
                pk = pb + rb @ np.array([float(knee[k]) for k in 'xyz'])
                centre = pk + rk @ np.array([0, 0, -half[2]])
                sphere = pk + rk @ rubber_offset
                foot = pb + rb @ np.array([float(poses[link_prefix+'_foot'][k]) for k in 'xyz'])
                for name, (p, r, h) in obstacles.items():
                    item = stats[name][leg]
                    if np.linalg.norm(centre-p) < np.linalg.norm(half)+np.linalg.norm(h)+.03:
                        box_depth = box_overlap_depth(centre, rk, half, p, r, h)
                        sphere_depth = -signed_clearance(sphere[None, :], [(p, r, h)],
                                                         rubber_radius, include_ground=False)[0]
                        depth = max(box_depth, sphere_depth)
                        item['box_overlaps'] += int(box_depth > 1e-6)
                        item['rubber_overlaps'] += int(sphere_depth > 1e-6)
                        item['penetration_over_1mm'] += int(depth > .001)
                        item['max_depth_mm'] = max(item['max_depth_mm'], float(depth*1000))
                        if depth > 1e-6:
                            item['first_overlap'] = stamp if item['first_overlap'] is None else item['first_overlap']
                            item['last_overlap'] = stamp
                            if mode is not None:
                                key = 'stance_overlap_samples' if mode & dict(LF=8, RF=4, LH=2, RH=1)[leg] else 'swing_overlap_samples'
                                item[key] += 1
                    if leg in previous:
                        old_time, old_foot = previous[leg]
                        a, b = r.T @ (old_foot-p), r.T @ (foot-p)
                        stair_entry = stair_entry_crossings and name.startswith('stair_')
                        plane_x = -h[0] if stair_entry else 0.
                        crossed = a[0] < plane_x <= b[0] if stair_entry else a[0]*b[0] < 0
                        if crossed:
                            fraction = (plane_x-a[0])/(b[0]-a[0])
                            crossing = a+fraction*(b-a)
                            above_step = not stair_entry or (b[0] > a[0] and crossing[2] >= h[2]+.019-.001)
                            if abs(crossing[1]) < h[1]-.019 and above_step:
                                item['crossings'].append(dict(time=old_time+fraction*(stamp-old_time),
                                                             direction=int(np.sign(b[0]-a[0]))))
                previous[leg] = stamp, foot
    if not complete_frames:
        raise ValueError('No complete four-leg Gazebo pose frames; use updated scenario_probe.py')
    result = dict(definition='Sampled URDF calf box OBB SAT and knee rubber sphere vs selected obstacle boxes; '
                             'model-relative poses composed with robot pose; crossing requires foot inside bar span',
                  crossing_reference=('positive stair entry face with foot sphere bottom at/above tread '
                                      '(1 mm tolerance); bar centre faces unchanged'
                                      if stair_entry_crossings else 'box centre faces'),
                  complete_frames=complete_frames, missing_frames=missing_frames, obstacles=stats)
    trial.with_suffix('.calf_geometry.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials', type=Path, nargs='+')
    parser.add_argument('--description', type=Path, default=Path(__file__).resolve().parents[3]/
                        'descriptions/cyberdog_description')
    parser.add_argument('--include-stairs', action='store_true', help='Also audit stair riser/tread boxes')
    parser.add_argument('--stair-entry-crossings', action='store_true',
                        help='Count +X stair entry crossings above each tread; retain bar centre crossings')
    args = parser.parse_args()
    if args.stair_entry_crossings and not args.include_stairs:
        parser.error('--stair-entry-crossings requires --include-stairs')
    for trial in args.trials:
        result = analyze(trial, args.description, args.include_stairs, args.stair_entry_crossings)
        print(trial, json.dumps(result['obstacles']))


if __name__ == '__main__':
    main()
