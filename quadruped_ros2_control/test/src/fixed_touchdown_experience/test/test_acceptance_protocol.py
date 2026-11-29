# 文件功能：验收协议回归测试：场景副本、速度换算、显露几何、时钟和失败诊断。
# 输入输出：使用受控样例或既有记录核对协议；这些测试不启动 Gazebo，也不提供新的整机成功率。
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('run_acceptance', ROOT/'scripts/run_acceptance.py')
protocol = importlib.util.module_from_spec(spec)
spec.loader.exec_module(protocol)
WS = next(p for p in ROOT.parents if (p/'src/quadruped_ros2_control/controllers').is_dir())
audit_spec = importlib.util.spec_from_file_location('audit_acceptance', ROOT/'scripts/audit_acceptance.py')
audit = importlib.util.module_from_spec(audit_spec)
audit_spec.loader.exec_module(audit)


# 类职责：组织不启动仿真的验收协议与审计函数单元测试。
class ProtocolTest(unittest.TestCase):
    # 函数功能：验证场景高度和速度换算、实时因子及测试范围，确认源世界未修改。
    def test_scene_height_speed_and_test_scope(self):
        world = WS/'src/quadruped_ros2_control/libraries/gz_quadruped_playground/worlds/stair10cm.sdf'
        reference = WS/'src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/reference.info'
        original = world.read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            destination, manifest = protocol.prepare(world, Path(folder)/'data', reference, real_time_factor=.65)
            self.assertEqual(world.read_bytes(), original)
            self.assertAlmostEqual(manifest['normalized_forward']*.35, .25)
            scene = ET.parse(destination).getroot().find('world')
            self.assertEqual(float(scene.findtext('./physics/real_time_factor')), .65)
            self.assertEqual(scene.findtext('./physics/max_step_size'),
                             ET.parse(world).getroot().findtext('./world/physics/max_step_size'))
            obstacles = [m for m in scene.findall('model')
                         if m.get('name', '').startswith('thin_obstacle')]
            self.assertEqual(len(obstacles), 5)
            tops = []
            for model in obstacles:
                z = float(model.findtext('pose').split()[2])
                height = float(model.findtext('.//collision/geometry/box/size').split()[2])
                self.assertAlmostEqual(z-height/2, 0)
                tops.append(round(100*(z+height/2)))
            self.assertEqual(sorted(tops), [2, 4, 6, 8, 10])
            self.assertLess(manifest['target_x'], -3.3)
            self.assertIn('no simulation result', json.loads((destination.parent/'protocol.json').read_text())['status'])

    # 函数功能：验证隔离显露时仅保留目标障碍，且几何位置和顶面高度正确。
    def test_isolated_reveal_preserves_selected_obstacle_geometry(self):
        world = WS/'src/quadruped_ros2_control/libraries/gz_quadruped_playground/worlds/stair10cm.sdf'
        reference = WS/'src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/reference.info'
        with tempfile.TemporaryDirectory() as folder:
            destination, manifest = protocol.prepare(
                world, Path(folder)/'data', reference, reveal_height=8, isolate_reveal=True)
            scene = ET.parse(destination).getroot().find('world')
            barriers = [m for m in scene.findall('model') if m.get('name', '').startswith('thin_obstacle')]
            self.assertEqual([m.get('name') for m in barriers], ['thin_obstacle'])
            self.assertEqual(manifest['obstacles'][0]['top_m'], .08)
            self.assertEqual(manifest['obstacles'][0]['pose'][:2], [-2.4, 0.])
            self.assertTrue(manifest['isolated_reveal'])

    # 函数功能：使用已知分段恒加速度轨迹验证非均匀保持区间的平均加速度误差诊断。
    def test_pose_acceleration_with_nonuniform_holds(self):
        control_times = np.array([0., .004, .009, .014, .018, .023])
        acceleration = np.array([2., -1., 4., 0., -3., 0.])
        feet = np.zeros((len(control_times), 1, 3))
        velocity = 0.3
        for i, dt in enumerate(np.diff(control_times)):
            feet[i+1, 0, 0] = feet[i, 0, 0] + velocity*dt + .5*acceleration[i]*dt**2
            velocity += acceleration[i]*dt
        pose_rows = [0, 2, 5]
        rows = [dict(mode='0', valid='1', sensor_LF='0', LF_command_accel_x=str(a),
                     LF_command_accel_y='0', LF_command_accel_z='0') for a in acceleration]

        # 函数功能：用当前受控测试数据调用平均加速度诊断，供注入误差前后重复比较。
        def check():
            return audit.pose_acceleration_check(rows, control_times, control_times[pose_rows], feet[pose_rows],
                                                 list(control_times), ('LF',), .5, .006)

        result = check()
        self.assertEqual(result['windows'], 1)
        self.assertAlmostEqual(result['max_mps2'], 0.)
        for row in rows:
            row['LF_command_accel_y'] = '0.6'
        result = check()
        self.assertAlmostEqual(result['max_mps2'], .6)
        self.assertEqual(result['above_budget'], 1)

    # 函数功能：验证单行各自可行但组合冲突时，完整 LP 能识别工作集以外的约束冲突。
    def test_qp_replay_detects_conflict_across_individually_possible_rows(self):
        with tempfile.TemporaryDirectory() as folder:
            snapshot = Path(folder)/'rejected.csv'
            snapshot.write_text('1\ncorridor,0.1,1,-1e20,0,1\nderivative,0.1,0,0.5,1e20,1\n')
            result = audit.rejected_qp_diagnosis(snapshot)
        self.assertEqual(result['individually_impossible'], 0)
        self.assertEqual(result['working_set_feasibility']['status'], 0)
        self.assertEqual(result['full_feasibility']['status'], 2)

    # 函数功能：验证正常和被并发日志打断的完整提交记录可解析，不完整记录不能通过。
    def test_map_commit_timestamp_requires_complete_record(self):
        prefix = '[ruby gz sim-4] Swing reveal map committed controller_time='
        self.assertEqual(audit.reveal_map_commit_time(prefix+'27.595 map_stamp_ns=27688000000'), 27.595)
        interrupted = prefix+'[INFO] Controller event\n[ruby gz sim-4] 27.595 map_stamp_ns=27688000000'
        self.assertEqual(audit.reveal_map_commit_time(interrupted), 27.595)
        self.assertIsNone(audit.reveal_map_commit_time(prefix+'[INFO] Controller event'))

    # 函数功能：验证预测力矩与下一控制周期施加力矩配对，并排除跨接触模式切换的样本。
    def test_torque_audit_pairs_next_tick_without_crossing_contact_switch(self):
        rows = []
        for index, mode in enumerate((6, 6, 9, 9)):
            row = dict(mode=str(mode), valid='1', actuator_model_valid='1')
            for joint in range(12):
                row[f'predicted_torque_{joint}'] = str(index)
                row[f'applied_torque_{joint}'] = str(index-.5)
            rows.append(row)
        times = .005*np.arange(4)
        result = audit.next_tick_torque_check(rows, times, times, list(times), .005)
        self.assertEqual(result['samples'], 2)
        self.assertAlmostEqual(result['max_nm'], .5)


if __name__ == '__main__':
    unittest.main()
