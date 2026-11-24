"""Recorded replay must preserve the production activation boundary and labels."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('replay', ROOT/'scripts/replay_rviz.py')
replay = importlib.util.module_from_spec(spec)
spec.loader.exec_module(replay)


class ReplayTest(unittest.TestCase):
    def test_real_recorded_activation_and_touchdown(self):
        source = ROOT/'data/protocol_20261122_matched/mechanism/mechanism_events.jsonl'
        e = replay.load_event(source, .12, 0)
        for t in (e['now'], e['end']):
            old = replay.BSpline(e['old']['knots'], e['old']['controls'], 5)(t)
            np.testing.assert_allclose(replay.sample(e, t), old, atol=1e-8)
        t = (e['start']+e['now'])/2
        np.testing.assert_allclose(replay.sample(e, t),
            replay.BSpline(e['old']['knots'], e['old']['controls'], 5)(t))
        with self.assertRaises(ValueError):
            replay.load_event(source, .12, -1)

    def test_physical_data_cannot_be_labeled_offline(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'event.jsonl'
            path.write_text(json.dumps(dict(height=.12, evidence='Gazebo', physical_commit=True))+'\n')
            with self.assertRaisesRegex(ValueError, 'offline'):
                replay.load_event(path, .12, 0)
