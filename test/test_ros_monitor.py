"""Run in the ROS workspace. No ROS graph or hardware is needed."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from ros_drive_soak import Monitor, Odometry, TwistStamped


class TestMonitor(unittest.TestCase):
    def test_windows(self):
        with tempfile.TemporaryDirectory() as folder, patch('ros_drive_soak.clock') as clock:
            clock.return_value = 100
            recorder = Monitor(Path(folder))
            cmd, odom = TwistStamped(), Odometry()
            cmd.twist.linear.x = .2
            for i in range(1300):
                clock.return_value = 100 + i * .04
                if not 990 <= i < 1000:
                    recorder.command(cmd)
                if not 650 <= i < 675:
                    odom.twist.twist.linear.x = .01 if 300 <= i < 340 else .2
                    recorder.odom(odom)
                recorder.tick()
                if i == 299:
                    self.assertFalse(list(Path(folder).glob('*.jsonl')))
            self.assertIsNone(recorder.output)
            paths = sorted(Path(folder).glob('*.jsonl'))
            self.assertEqual(len(paths), 3)
            for path, reason in zip(paths, ['mismatch', 'odom_gap', 'cmd_gap']):
                rows = [json.loads(line) for line in path.read_text().splitlines()]
                detected, cleared = [row for row in rows if 'event' in row]
                self.assertEqual(detected['reason'], reason)
                self.assertEqual(cleared['event'], 'cleared')
                self.assertGreater(detected['monotonic'] - rows[0]['monotonic'], 9.9)
                self.assertGreater(rows[-1]['monotonic'] - cleared['monotonic'], 9.9)
                self.assertEqual({row['topic'] for row in rows if 'msg' in row},
                                 {'cmd_vel', 'wheel_odom'})


if __name__ == '__main__':
    unittest.main()
