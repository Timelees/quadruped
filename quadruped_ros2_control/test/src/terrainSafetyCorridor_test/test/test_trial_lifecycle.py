"""Run with python3 -m unittest discover -s <package>/test -p test_trial_lifecycle.py."""
import os
import json
import hashlib
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import run_trial
from rviz_trial_status import latest_status
from run_trial import stop_trial, trial_processes


class TrialLifecycleTests(unittest.TestCase):
    def test_manifest_hashes_selected_controller_overlay(self):
        with tempfile.TemporaryDirectory() as directory:
            prefix = Path(directory)/'controller_overlay'
            library = prefix/'lib/ocs2_quadruped_controller/libocs2_quadruped_controller.so'
            library.parent.mkdir(parents=True)
            library.write_bytes(b'isolated baseline controller')
            world = Path(directory)/'world.sdf'
            world.write_text('<sdf version="1.7"><world name="stair10cm"/></sdf>')
            output = Path(directory)/'trial.json'
            with patch.object(sys, 'argv', ['run_trial.py', '--scenario', 'trot',
                                           '--world', str(world), '--output', str(output)]), \
                    patch.object(run_trial, 'available_memory_bytes', return_value=2**32), \
                    patch('ament_index_python.packages.get_package_prefix', return_value=str(prefix)), \
                    patch.object(run_trial.subprocess, 'Popen', side_effect=RuntimeError('launch reached')):
                with self.assertRaisesRegex(RuntimeError, 'launch reached'):
                    run_trial.main()
            manifest = json.loads(output.with_suffix('.manifest.json').read_text())
            self.assertEqual(manifest[str(library)], hashlib.sha256(library.read_bytes()).hexdigest())
            self.assertEqual(manifest['trial.controller']['library'], str(library))
            self.assertNotIn('install/ocs2_quadruped_controller/lib/ocs2_quadruped_controller/'
                             'libocs2_quadruped_controller.so', manifest)

    def test_multi_obstacle_world_reaches_launch_without_legacy_obstacle(self):
        with tempfile.TemporaryDirectory() as directory:
            world = Path(directory)/'multi.sdf'
            world.write_text('<sdf version="1.7"><world name="stair10cm">'
                             '<model name="thin_obstacle_12cm"/></world></sdf>')
            output = Path(directory)/'trial.json'
            with patch.object(sys, 'argv', ['run_trial.py', '--scenario', 'trot',
                                           '--body-height', '.29',
                                           '--world', str(world), '--output', str(output)]), \
                    patch.object(run_trial, 'available_memory_bytes', return_value=2**32), \
                    patch.object(run_trial.subprocess, 'Popen', side_effect=RuntimeError('launch reached')):
                with self.assertRaisesRegex(RuntimeError, 'launch reached'):
                    run_trial.main()
            manifest = json.loads(output.with_suffix('.manifest.json').read_text())
            self.assertIsNone(manifest['trial.obstacle'])
            reference=output.with_suffix('.reference.info').read_bytes()
            self.assertIn(b'0.29;',reference)
            self.assertEqual(manifest['trial.reference.info'],hashlib.sha256(reference).hexdigest())
            self.assertIn('thin_obstacle_12cm', output.with_suffix('.world.sdf').read_text())

    def test_single_obstacle_override_rejects_multi_obstacle_world(self):
        with tempfile.TemporaryDirectory() as directory:
            world = Path(directory)/'multi.sdf'
            world.write_text('<sdf version="1.7"><world name="stair10cm"/></sdf>')
            with patch.object(sys, 'argv', ['run_trial.py', '--scenario', 'obstacle',
                                           '--world', str(world), '--obstacle-height', '.12',
                                           '--output', str(Path(directory)/'trial.json')]), \
                    patch.object(run_trial, 'available_memory_bytes', return_value=2**32), \
                    patch.object(run_trial.subprocess, 'Popen') as spawn, patch('sys.stderr'):
                with self.assertRaises(SystemExit) as error:
                    run_trial.main()
                self.assertEqual(error.exception.code, 2)
                spawn.assert_not_called()

    def test_rviz_distinguishes_candidate_from_control_application(self):
        admitted = latest_status('Swing replan leg=0 outcome=1 reason= replan_ms=2 stats={}')
        self.assertIn('not yet applied', admitted[0])
        rejected = latest_status('Swing replan leg=0 outcome=4 reason=candidate QP failed replan_ms=2 stats={}')
        self.assertEqual(rejected, ('REPLAN REJECTED', 'candidate QP failed'))
        self.assertEqual(latest_status('Swing replan applied leg=0 activation=1 now=1')[0],
                         'APPLIED at control boundary')
        self.assertIsNone(latest_status('ordinary log output'))

    def test_oracle_map_cannot_be_mislabeled_as_perception(self):
        with patch.object(sys, 'argv', ['run_trial.py', '--scenario', 'obstacle',
                                       '--map-visible-from-start', '--controlled-reveal',
                                       '--output', '/tmp/not_started.json']), \
                patch.object(run_trial.subprocess, 'Popen') as spawn, patch('sys.stderr'):
            with self.assertRaises(SystemExit) as error:
                run_trial.main()
            self.assertEqual(error.exception.code, 2)
            spawn.assert_not_called()

    def test_invalid_domain_prevents_launch(self):
        with patch.object(sys, 'argv', ['run_trial.py', '--scenario', 'trot', '--domain', '233',
                                       '--output', '/tmp/not_started.json']), \
                patch.object(run_trial.subprocess, 'Popen') as spawn, patch('sys.stderr'):
            with self.assertRaises(SystemExit) as error:
                run_trial.main()
            self.assertEqual(error.exception.code, 2)
            spawn.assert_not_called()

    def test_low_memory_prevents_launch(self):
        with patch.object(sys, 'argv', ['run_trial.py', '--scenario', 'trot', '--output', '/tmp/not_started.json']), \
                patch.object(run_trial, 'available_memory_bytes', return_value=0), \
                patch.object(run_trial.subprocess, 'Popen') as spawn, \
                patch('sys.stderr'):
            with self.assertRaises(SystemExit) as error:
                run_trial.main()
            self.assertEqual(error.exception.code, 2)
            spawn.assert_not_called()

    def test_reaps_separate_group_after_launch_exit_and_preserves_other_trial(self):
        partition = 'terrain_cleanup_test_' + uuid.uuid4().hex
        env = dict(os.environ, GZ_PARTITION=partition)
        other = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'],
                                 env=dict(env, GZ_PARTITION=partition + '_other'))
        launch = subprocess.Popen(
            [sys.executable, '-c',
             'import subprocess,sys; '
             'p=subprocess.Popen([sys.executable,"-c","import time; time.sleep(30)"],'
             'start_new_session=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL); '
             'print(p.pid,flush=True)'], env=env, stdout=subprocess.PIPE, text=True)
        try:
            child = int(launch.stdout.readline())
            launch.wait(timeout=5)
            self.assertIn(child, trial_processes(partition))
            stop_trial(launch, partition)
            self.assertEqual(trial_processes(partition), [])
            self.assertIsNone(other.poll())
        finally:
            stop_trial(launch, partition)
            launch.stdout.close()
            other.terminate()
            other.wait(timeout=5)


if __name__ == '__main__':
    unittest.main()
