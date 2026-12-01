#!/usr/bin/env python3
"""Check the position and joint-tube metrics, including thresholds and missing data."""
import numpy as np
from analyze_tracking_repeats import aggregate, tube_ratio

bounds = dict(position=.01, velocity=.3, coupling=.35, omega=10., pe=.001, ve=.01)
assert tube_ratio(np.zeros((1, 3)), np.zeros((1, 3)), bounds)[0] < 1
assert tube_ratio(np.array([[.0081, 0, 0]]), np.zeros((1, 3)), bounds)[0] > 1
assert tube_ratio(np.zeros((1, 3)), np.array([[.1, 0, 0]]), bounds)[0] > 1

samples = [dict(truth_error_m=error, core_phase=core, estimated_tube_ratio=ratio)
           for error, core, ratio in [(.020, True, 1.), (.030, True, 1.1),
                                       (np.nan, True, np.nan), (.010, False, 2.)]]
summary = aggregate(samples)
assert summary['peak_error_m'] == .030
assert np.isclose(summary['rms_error_m'], np.sqrt((.020**2 + .030**2 + .010**2)/3))
assert summary['above20_fraction'] == 1/3
assert summary['truth_samples'] == 3
assert summary['core_samples'] == 3
assert summary['core_tube_unknown_samples'] == 1
assert summary['core_tube_violation_fraction'] == .5
assert aggregate([])['core_tube_violation_fraction'] is None
assert aggregate([])['above20_fraction'] is None
print('Tracking analysis checks passed')
