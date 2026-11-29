# 文件功能：离线 RViz 回放回归测试，核对激活/终端边界和证据标签。
# 输入输出：使用受控样例或既有记录核对协议；这些测试不启动 Gazebo，也不提供新的整机成功率。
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


# 类职责：组织已记录事件的离线回放边界与来源标签测试。
class ReplayTest(unittest.TestCase):
    # 函数功能：从已有机制记录核对激活点、触地点及激活前轨迹，并拒绝负索引。
    def test_real_recorded_activation_and_touchdown(self):
        source = ROOT/'data/current_20261127/mechanism/mechanism_events.jsonl'
        e = replay.load_event(source, .12, 0)
        for t in (e['now'], e['end']):
            old = replay.BSpline(e['old']['knots'], e['old']['controls'], 5)(t)
            np.testing.assert_allclose(replay.sample(e, t), old, atol=1e-8)
        t = (e['start']+e['now'])/2
        np.testing.assert_allclose(replay.sample(e, t),
            replay.BSpline(e['old']['knots'], e['old']['controls'], 5)(t))
        with self.assertRaises(ValueError):
            replay.load_event(source, .12, -1)

    # 函数功能：验证标为 Gazebo 实际提交的事件不能作为离线机制回放输入。
    def test_physical_data_cannot_be_labeled_offline(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'event.jsonl'
            path.write_text(json.dumps(dict(height=.12, evidence='Gazebo', physical_commit=True))+'\n')
            with self.assertRaisesRegex(ValueError, 'offline'):
                replay.load_event(path, .12, 0)
