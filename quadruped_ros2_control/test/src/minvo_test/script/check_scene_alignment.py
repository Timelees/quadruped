#!/usr/bin/env python3
"""Check paired production exports, without requiring identical optimized curves."""
import argparse
import csv
from pathlib import Path
import yaml


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def check_pair(minvo, corridor, fixtures, optimized=False):
    for scene, other in [('single', 'bar'), ('pillars', 'pillars'), ('stairs', 'stairs')]:
        config = yaml.safe_load((fixtures / f'{scene}.yaml').read_text())
        assert yaml.safe_load((minvo / scene / 'config.yaml').read_text()) == config, f'{scene}: stale MINVO export'
        assert yaml.safe_load((corridor / f'{other}_config.yaml').read_text()) == config, f'{scene}: stale corridor export'
        def terrain(path):
            return {(round(float(r['x']), 9), round(float(r['y']), 9)): float(r['z']) for r in rows(path)}
        expected = terrain(minvo / scene / 'map.csv')
        curves = rows(minvo / scene / 'trajectories.csv')
        manifest = rows(corridor / f'{other}_swings.csv')
        assert len(manifest) == len(config['swings']), f'{scene}: swing count'
        for i, entry in enumerate(manifest):
            stem = entry['stem']
            actual = terrain(corridor / f'{stem}_terrain.csv')
            assert expected.keys() == actual.keys(), f'{stem}: map grid mismatch'
            assert max(abs(z-actual[xy]) for xy, z in expected.items()) < 1e-7, f'{stem}: map heights'
            metric = rows(corridor / f'{stem}_metrics.csv')[0]
            duration, radius = float(metric['duration']), float(metric['foot_radius'])
            assert abs(duration-config['swings'][i]['duration']) < 1e-10, f'{stem}: duration'
            assert abs(radius-config['foot_radius']) < 1e-10, f'{stem}: radius'
            # 600 and 2000 samples have 201 common phase positions; no resampling of curves.
            reference = {round(float(r['t'])/duration*6000): r for r in curves
                         if int(r['swing']) == i and r['method'] == 'reference'}
            output = {round(float(r['t'])/duration*6000): r for r in curves
                      if int(r['swing']) == i and r['method'] == 'MINVO'}
            paired = 0
            for r in rows(corridor / f'{stem}_trajectory.csv'):
                key = round(float(r['time'])/duration*6000)
                if key not in reference:
                    continue
                for axis in ('x', 'y', 'z'):
                    value = float(r[f'ref_{axis}']) - (radius if axis == 'z' else 0)
                    assert abs(value-float(reference[key][axis])) < 1e-8, f'{stem}: reference {axis} differs'
                if optimized:
                    for axis in ('x', 'y', 'z'):
                        value = float(r[f'opt_{axis}']) - (radius if axis == 'z' else 0)
                        assert abs(value-float(output[key][axis])) < 1e-8, f'{stem}: optimized {axis} differs'
                paired += 1
            assert paired >= 201, f'{stem}: insufficient shared samples'
        print(f'{scene}/{other}: identical fixture, map, contact reference' +
              (' and controller output' if optimized else '') + f' ({len(manifest)} swings)')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    root = Path(__file__).resolve().parents[1]
    parser.add_argument('--minvo-data', type=Path, default=root / 'data')
    parser.add_argument('--corridor-data', type=Path, default=root.parent / 'terrainSafetyCorridor_test/data/swing_sequences')
    parser.add_argument('--optimized', action='store_true', help='Also require identical controller outputs')
    parser.add_argument('--fixtures', type=Path, default=root / 'config')
    args = parser.parse_args()
    check_pair(args.minvo_data, args.corridor_data, args.fixtures, args.optimized)
