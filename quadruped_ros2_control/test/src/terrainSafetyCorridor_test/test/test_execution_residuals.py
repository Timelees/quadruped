import sys
from pathlib import Path
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_support_recovery import prediction_residuals
from run_stability_suite import accepted


class ExecutionResidualTest(unittest.TestCase):
    def test_failed_or_missing_geometry_audit_cannot_pass(self):
        row = dict(result='passed', capture_incomplete=False, metadata_recovered=False,
                   controller_sha256='tested', wbc_invalid_samples=0,
                   mpc_failure_before_probe_cleanup=0, max_abs_roll=0., max_abs_pitch=0.,
                   calf_audit=dict(missing_frames=0, obstacles={'bar': {
                       leg: dict(crossed_in_span=True, penetration_over_1mm=0)
                       for leg in ('LF', 'RF', 'LH', 'RH')}}),
                   foot_audit={leg: dict(penetration_below_minus_1mm_samples=0)
                               for leg in ('LF', 'RF', 'LH', 'RH')})
        self.assertFalse(accepted(row, 0, 'tested', 1))
        row['audit_returncodes'] = {'calf': 0, 'foot': 1}
        self.assertFalse(accepted(row, 0, 'tested', 1))
        row['audit_returncodes']['foot'] = 0
        self.assertTrue(accepted(row, 0, 'tested', 1))

    def test_unadmitted_motion_and_contact_boundaries(self):
        names = ['sim_time', 'valid', 'actuator_model_valid', 'mode']
        names += [f'{leg}_{kind}_{axis}' for leg in ('LF', 'RF', 'LH', 'RH')
                  for kind in ('v', 'command_accel') for axis in 'xyz']
        data = np.zeros(5, dtype=[(name, float) for name in names])
        data['sim_time'] = np.arange(5) * .005
        data['valid'] = data['actuator_model_valid'] = 1
        data['mode'] = [7, 7, 15, 7, 7]  # only LF swings; touchdown is not a hold
        data['LF_v_x'] = [0, .03, 9, 0, .04]
        # No safety-status/corridor column exists: unadmitted motion must count.
        np.testing.assert_allclose(prediction_residuals(data, .01, .006), [2, 4])
        np.testing.assert_allclose(prediction_residuals(data, 0., .006), [6, 8])
        data['actuator_model_valid'][0] = 0
        np.testing.assert_allclose(prediction_residuals(data, .01, .006), [4])
        data['LF_command_accel_x'][3] = np.nan
        self.assertEqual(len(prediction_residuals(data, .01, .006)), 0)

    def test_interior_phase_keeps_separate_full_statistic(self):
        names = ['sim_time', 'valid', 'actuator_model_valid', 'mode']
        names += [f'{leg}_{kind}_{axis}' for leg in ('LF', 'RF', 'LH', 'RH')
                  for kind in ('v', 'command_accel') for axis in 'xyz']
        data = np.zeros(11, dtype=[(name, float) for name in names])
        data['sim_time'] = np.arange(11) * .005
        data['valid'] = data['actuator_model_valid'] = 1
        data['mode'] = [15] + [7] * 8 + [15, 15]
        data['LF_v_x'][2:9] = .05  # one disturbance near lift-off
        full = prediction_residuals(data, .01, .006)
        interior = prediction_residuals(data, .01, .006, .25)
        self.assertEqual(len(full), 7)
        self.assertGreater(full.max(), 5.)
        self.assertGreater(len(interior), 0)
        self.assertEqual(interior.max(), 0.)


if __name__ == '__main__':
    unittest.main()
