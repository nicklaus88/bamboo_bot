"""Offline checks: python3 -m unittest discover -v -s recording/tests."""

import contextlib
import io
import sys
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'nodes'))
import record_teleop as recorder  # noqa: E402


class RecorderTests(unittest.TestCase):
    def test_defaults_capture_commands_localization_sensors_and_transforms(self):
        args = recorder.parser().parse_args([])
        topics = recorder.topics_for(args)
        for topic in (
            '/a200_0305/cmd_vel', '/a200_0305/platform/odom', '/a200_0305/platform/odom/filtered',
            '/a200_0305/sensors/imu_0/data', '/a200_0305/sensors/imu_0/mag',
            '/a200_0305/sensors/gps_0/fix', '/a200_0305/sensors/gps_0/vel',
            '/a200_0305/sensors/lidar3d_0/scan',
            '/tf', '/tf_static', '/a200_0305/tf', '/a200_0305/tf_static',
            '/a200_0305/robot_description',
        ):
            self.assertIn(topic, topics)
        self.assertFalse(any('realsense' in topic for topic in topics))
        self.assertNotIn('/a200_0305/sensors/lidar3d_0/points', topics)
        self.assertEqual(len(topics), len(set(topics)))

    def test_extra_topics_added_once(self):
        args = recorder.parser().parse_args([
            '--extra-topic', '/a200_0305/sensors/lidar3d_0/points', '--extra-topic', '/tf',
        ])
        topics = recorder.topics_for(args)
        self.assertIn('/a200_0305/sensors/lidar3d_0/points', topics)
        self.assertEqual(topics.count('/tf'), 1)

    def test_mcap_chunk_compression_and_split_size(self):
        args = recorder.parser().parse_args(['--split-size-mb', '2048'])
        command = recorder.build_command(args, Path('/tmp/bags/run with spaces'))
        self.assertEqual(command[command.index('--storage') + 1], 'mcap')
        self.assertEqual(command[command.index('--storage-preset-profile') + 1], 'zstd_fast')
        self.assertEqual(command[command.index('--max-bag-size') + 1], str(2048 * 1024 * 1024))
        self.assertEqual(command[command.index('--output') + 1], '/tmp/bags/run with spaces')
        self.assertNotIn('--compression-mode', command)
        self.assertNotIn('--no-discovery', command)

    def test_dry_run_has_no_files_or_ros_side_effects(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'not-created'
            with patch.object(recorder.subprocess, 'run') as run, \
                    patch.object(recorder.os, 'execv') as execute, \
                    contextlib.redirect_stdout(io.StringIO()) as printed:
                result = recorder.main(['--name', 'test_01', '--output-dir', str(output), '--dry-run'])
            self.assertEqual(result, 0)
            self.assertFalse(output.exists())
            run.assert_not_called()
            execute.assert_not_called()
            self.assertIn('test_01_', printed.getvalue())

    def test_invalid_arguments_rejected_before_recording(self):
        for argv in (['--name', '../bad'], ['--split-size-mb', '-1'],
                     ['--extra-topic', 'relative'], ['--extra-topic', '/bad topic']):
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    recorder.main(argv + ['--dry-run'])
                self.assertEqual(error.exception.code, 2)


if __name__ == '__main__':
    unittest.main()
