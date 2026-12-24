import os
from pathlib import Path
import re
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from run_trial import override_task, unexpected_passive, gait_metadata


class TrialGaitTest(unittest.TestCase):
    def test_metadata_reads_loaded_default_transfers(self):
        with tempfile.TemporaryDirectory() as folder:
            gait = Path(folder)/'gait.info'
            gait.write_text('''trot
{
 modeSequence { [0] LF_RH [1] STANCE [2] RF_LH [3] STANCE }
 switchingTimes { [0] 0 [1] .4 [2] .48 [3] .88 [4] .96 }
}
''')
            actual = gait_metadata(gait)
            self.assertEqual(actual['mode_sequence'], ['LF_RH', 'STANCE', 'RF_LH', 'STANCE'])
            self.assertEqual(actual['support_transfer_s'], .08)
            self.assertEqual(actual['swing_duration_s'], .4)

    def test_passive_cleanup_does_not_override_completed_trial(self):
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder)/'trial.json'
            message = b'Switched from OCS2 State to passive'
            self.assertFalse(unexpected_passive(output, b'MRT released'))
            self.assertTrue(unexpected_passive(output, message))
            output.with_suffix('.probe_completed.json').write_text('{"result":"passed","cleanup_command":1}\n')
            self.assertFalse(unexpected_passive(output, message))

    def test_crawl_uses_three_supports_and_fixed_transfer(self):
        workspace = next(path for path in Path(__file__).resolve().parents
                         if (path/'src/quadruped_ros2_control/descriptions').is_dir())
        description=workspace/'src/quadruped_ros2_control/descriptions/cyberdog_description'
        with tempfile.TemporaryDirectory() as folder:
            config=override_task(dict(os.environ),description,Path(folder)/'trial.json',{},.4,
                                 support_duration=.08,contact_gait='crawl')
            copied=(config/'gait.info').read_text()
            block=re.search(r'(?ms)^trot\s*\{.*?switchingTimes\s*\{([^}]*)',copied)[1]
            times=[float(value) for value in re.findall(r'\[\d+\]\s+(\S+)',block)]
            for actual,expected in zip(times,[0.,.4,.48,.88,.96,1.36,1.44,1.84,1.92]):
                self.assertAlmostEqual(actual,expected)
            self.assertEqual(len(times),9)
            modes=re.search(r'(?ms)^trot\s*\{.*?modeSequence\s*\{([^}]*)',copied)[1]
            self.assertEqual(re.findall(r'\[\d+\]\s+(\S+)',modes),[
                'LF_RF_RH','STANCE','RF_LH_RH','STANCE','LF_RF_LH','STANCE','LF_LH_RH','STANCE'])

    def test_support_transfer_preserves_fixed_swings(self):
        workspace = next(path for path in Path(__file__).resolve().parents
                         if (path/'src/quadruped_ros2_control/descriptions').is_dir())
        description=workspace/'src/quadruped_ros2_control/descriptions/cyberdog_description'
        original=(description/'config/ocs2/gait.info').read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            config=override_task(dict(os.environ),description,Path(folder)/'trial.json',{},.4,
                                 support_duration=.08)
            copied=(config/'gait.info').read_text()
            block=re.search(r'(?ms)^trot\s*\{.*?switchingTimes\s*\{([^}]*)',copied)[1]
            times=[float(value) for value in re.findall(r'\[\d+\]\s+(\S+)',block)]
            self.assertEqual(times,[0.,.4,.48,.88,.96])
            modes=re.search(r'(?ms)^trot\s*\{.*?modeSequence\s*\{([^}]*)',copied)[1]
            self.assertEqual(re.findall(r'\[\d+\]\s+(\S+)',modes),['LF_RH','STANCE','RF_LH','STANCE'])
            self.assertEqual(copied.split('\nstanding_trot\n',1)[1],original.decode().split('\nstanding_trot\n',1)[1])
        self.assertEqual((description/'config/ocs2/gait.info').read_bytes(),original)

    def test_duration_override_is_isolated_and_keeps_other_gaits(self):
        workspace = next(path for path in Path(__file__).resolve().parents
                         if (path/'src/quadruped_ros2_control/descriptions').is_dir())
        description=workspace/'src/quadruped_ros2_control/descriptions/cyberdog_description'
        original=(description/'config/ocs2/gait.info').read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            config=override_task(dict(os.environ),description,Path(folder)/'trial.json',{},.6)
            copied=(config/'gait.info').read_text()
            block=re.search(r'(?ms)^trot\s*\{.*?switchingTimes\s*\{([^}]*)',copied)[1]
            times=[float(value) for value in re.findall(r'\[\d+\]\s+(\S+)',block)]
            self.assertEqual(times,[0.,.6,1.2])
            self.assertEqual(copied.split('\nstanding_trot\n',1)[1],original.decode().split('\nstanding_trot\n',1)[1])
        self.assertEqual((description/'config/ocs2/gait.info').read_bytes(),original)


if __name__=='__main__':
    unittest.main()
