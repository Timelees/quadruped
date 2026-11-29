"""Regression for export alignment: detect stale inputs and coordinate mismatch."""
import csv
from pathlib import Path
import tempfile
import unittest
import yaml
from check_scene_alignment import check_pair


def write_csv(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)


class AlignmentTest(unittest.TestCase):
    def test_coordinate_conversion_and_mismatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            mini, corridor, fixtures = (root / name for name in ('minvo', 'corridor', 'fixtures'))
            fixtures.mkdir()
            for scene, other in [('single', 'bar'), ('pillars', 'pillars'), ('stairs', 'stairs')]:
                folder = mini / scene
                folder.mkdir(parents=True)
                config = dict(foot_radius=.019, swings=[dict(duration=.4)])
                text = yaml.safe_dump(config)
                (fixtures / f'{scene}.yaml').write_text(text)
                (folder / 'config.yaml').write_text(text)
                terrain = [dict(x=0, y=.1, z=0)]
                write_csv(folder / 'map.csv', terrain)
                stem = other + '_swing0'
                write_csv(corridor / f'{other}_swings.csv', [dict(swing=0, stem=stem)])
                (corridor / f'{other}_config.yaml').write_text(text)
                write_csv(corridor / f'{stem}_terrain.csv', terrain)
                write_csv(corridor / f'{stem}_metrics.csv', [dict(duration=.4, foot_radius=.019)])
                write_csv(folder / 'trajectories.csv', [dict(swing=0, method=method, t=.4*i/600,
                          x=i/600, y=.1, z=.1) for method in ('reference', 'MINVO') for i in range(601)])
                write_csv(corridor / f'{stem}_trajectory.csv', [dict(time=.4*i/2000, ref_x=i/2000,
                          ref_y=.1, ref_z=.119, opt_x=i/2000, opt_y=.1, opt_z=.119) for i in range(2001)])
            check_pair(mini, corridor, fixtures, optimized=True)
            path = corridor / 'bar_swing0_trajectory.csv'
            original = path.read_text()
            with path.open() as stream:
                data = list(csv.DictReader(stream))
            data[100]['opt_z'] = .12
            write_csv(path, data)
            with self.assertRaisesRegex(AssertionError, 'optimized z differs'):
                check_pair(mini, corridor, fixtures, optimized=True)
            path.write_text(original.replace('0.119', '0.120'))
            with self.assertRaisesRegex(AssertionError, 'reference z differs'):
                check_pair(mini, corridor, fixtures)
            (mini / 'single/config.yaml').write_text('{}')
            with self.assertRaisesRegex(AssertionError, 'stale MINVO export'):
                check_pair(mini, corridor, fixtures)


if __name__ == '__main__':
    unittest.main()
