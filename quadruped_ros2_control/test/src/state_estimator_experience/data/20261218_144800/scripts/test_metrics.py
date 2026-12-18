import unittest

import numpy as np

from metrics import evaluate


class TestMetrics(unittest.TestCase):
    def setUp(self):
        t = np.linspace(0, 3, 201)
        z = t*0
        poses = np.column_stack((t,z,z,z,z,z,z+1))
        self.data = np.column_stack((t,poses,poses))

    def test_offset_and_quaternion_sign(self):
        self.data[:,9] = .3
        self.data[::2,14] *= -1
        result = evaluate(self.data,3)
        self.assertAlmostEqual(result['ATE_pos'],.3)
        for key in ['ATE_att','RPE_pos','RPE_att']:
            self.assertAlmostEqual(result[key],0.)

    def test_interpolated_distance_and_angle(self):
        self.data[:,8] *= 1.1
        self.assertAlmostEqual(evaluate(self.data,3)['RPE_pos'],.1)
        self.data[:,13] = np.sin(self.data[:,0]*.1)
        self.data[:,14] = np.cos(self.data[:,0]*.1)
        self.assertAlmostEqual(evaluate(self.data,3)['RPE_att'],.2, places=7)

    def test_rigid_frame(self):
        self.data[:,8] = 0
        self.data[:,9] = self.data[:,0]
        self.data[:,13:] = np.sqrt(.5)
        result = evaluate(self.data,3)
        self.assertAlmostEqual(result['ATE_att'],np.pi/2)
        self.assertAlmostEqual(result['RPE_pos'],0.)
        self.assertAlmostEqual(result['RPE_att'],0.)

    def test_gap_and_short_run(self):
        with self.assertRaises(ValueError):
            evaluate(np.delete(self.data, range(40,80),axis=0),3)
        with self.assertRaises(ValueError):
            evaluate(self.data,.9)


if __name__ == '__main__':
    unittest.main()
