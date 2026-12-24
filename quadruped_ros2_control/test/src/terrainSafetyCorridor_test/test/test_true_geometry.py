import csv
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_true_geometry import LEGS, LINKS, analyze, rotation, signed_clearance, true_feet


class TrueGeometryTests(unittest.TestCase):
    def test_model_relative_link_pose_is_composed(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'poses.csv'
            with path.open('w') as stream:
                writer = csv.writer(stream)
                writer.writerow(['sim_time', 'name', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
                writer.writerow([1, 'robot', 2, 3, 1, 0, 0, math.sqrt(.5), math.sqrt(.5)])
                for link in LINKS:
                    writer.writerow([1, link, 1, 0, 0, 0, 0, 0, 1])
            times, feet = true_feet(path)
            np.testing.assert_allclose(times, [1])
            np.testing.assert_allclose(feet[0], np.tile([2, 4, 1], (4, 1)), atol=1e-12)

    def test_rotated_box_signed_sphere_clearance(self):
        q = np.array([0, 0, math.sqrt(.5), math.sqrt(.5)])
        boxes = [(np.array([0, 0, 1]), rotation(q), np.array([1, .5, .5]))]
        values = signed_clearance(np.array([[0, 1.1, 1], [0, .9, 1]]), boxes)
        np.testing.assert_allclose(values, [.081, -.119], atol=1e-12)

    def test_loaded_swing_contact_is_reported_without_penetration(self):
        with tempfile.TemporaryDirectory() as directory:
            trial = Path(directory)/'trial.json'
            world = trial.with_suffix('.world.sdf')
            world.write_text('<sdf><world><model name="bar"><link name="bar">'
                '<collision name="bar"><pose>0 0 .05 0 0 0</pose>'
                '<geometry><box><size>.03 1 .1</size></box></geometry>'
                '</collision></link></model></world></sdf>')
            with trial.with_name('trial_gz_poses.csv').open('w') as stream:
                writer = csv.writer(stream)
                writer.writerow(['sim_time', 'name', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
                writer.writerow([1, 'robot', 0, 0, 0, 0, 0, 0, 1])
                for link in LINKS:
                    writer.writerow([1, link, 0, 0, .119, 0, 0, 0, 1])
            with trial.with_name('trial_wbc.csv').open('w') as stream:
                writer = csv.DictWriter(stream, fieldnames=['ros_time', 'mode']+
                    [leg+suffix for leg in LEGS for suffix in ('_safety_status',)]+
                    ['sensor_'+leg for leg in LEGS])
                writer.writeheader()
                writer.writerow(dict(ros_time=1, mode=6,
                    **{leg+'_safety_status': 17 for leg in LEGS},
                    **{'sensor_'+leg: 183 if leg == 'RH' else 0 for leg in LEGS}))
            result = analyze(trial, world)['legs']
            self.assertEqual(result['RH']['scheduled_swing']['penetration_below_minus_1mm_samples'], 0)
            self.assertEqual(result['RH']['active_noncontact']['samples'], 1)
            self.assertEqual(result['RH']['loaded_swing_near_obstacle']['samples'], 1)
            self.assertEqual(result['RH']['loaded_swing_near_obstacle']['maximum_sensor_force_n'], 183)
            self.assertEqual(result['LF']['loaded_swing_near_obstacle']['samples'], 0)


if __name__ == '__main__':
    unittest.main()
