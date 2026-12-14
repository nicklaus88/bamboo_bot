#!/usr/bin/env python3
"""Record Husky teleop, IMU, GPS and lidar data to Foxglove-compatible MCAP bags."""

import argparse
from datetime import datetime
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys


ROBOT = '/a200_0305'
ROOT = Path(__file__).resolve().parents[1]  # module root
QOS_FILE = ROOT / 'config' / 'recording_qos.yaml'


def topics_for(args):
    topics = [
        f'{ROBOT}/{suffix}' for suffix in (
            'cmd_vel', 'platform/cmd_vel', 'platform/cmd_vel_out',
            'joy_teleop/cmd_vel', 'joy_teleop/joy', 'rc_teleop/cmd_vel',
            'platform/odom', 'platform/odom/filtered',
            'platform/joint_states', 'platform/dynamic_joint_states',
            'platform/emergency_stop', 'platform/safety_stop', 'platform/bms/state',
            'diagnostics', 'diagnostics_agg', 'diagnostics_toplevel_state',
            'tf', 'tf_static', 'robot_description',
            # Localization sensors (GPS/EKF tuning)
            'sensors/imu_0/data', 'sensors/imu_0/mag', 'sensors/imu_0/rpy',
            'sensors/gps_0/fix', 'sensors/gps_0/vel', 'sensors/gps_0/heading',
            'sensors/gps_0/time_reference',
            # Lidar: 2D scan only (~80 KB/s). Full cloud is ~6.5 MB/s; add it with
            # --extra-topic /a200_0305/sensors/lidar3d_0/points when recording on the robot.
            'sensors/lidar3d_0/scan',
        )
    ]
    topics += ['/tf', '/tf_static', '/rosout']
    topics += args.extra_topic
    return list(dict.fromkeys(topics))


def build_command(args, output, ros2='ros2'):
    command = [
        ros2, 'bag', 'record', '--storage', 'mcap',
        '--storage-preset-profile', 'zstd_fast',
        '--output', str(output),
        '--qos-profile-overrides-path', str(QOS_FILE),
        '--disable-keyboard-controls',
    ]
    if args.split_size_mb:
        command += ['--max-bag-size', str(args.split_size_mb * 1024 * 1024)]
    return command + ['--topics'] + topics_for(args)


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--name', help='Run label, e.g. hallway_01 (timestamp is always appended)')
    p.add_argument('--output-dir', type=Path, default=ROOT / 'bags',
                   help='Parent directory for recordings (default: bags/ in the recording module; on the laptop use data/bags)')
    p.add_argument('--extra-topic', action='append', default=[], help='Additional absolute topic; repeat as needed')
    p.add_argument('--split-size-mb', type=int, default=0,
                   help='Split at approximately this many MiB (default: 0, no splitting)')
    p.add_argument('--dry-run', action='store_true', help='Print plan without ROS, recording, or creating files')
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    if args.name and not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', args.name):
        p.error('--name must start with a letter/digit and contain only letters, digits, _ or -')
    if args.split_size_mb < 0:
        p.error('--split-size-mb must be nonnegative')
    for topic in args.extra_topic:
        if not re.fullmatch(r'/(?:[A-Za-z_][A-Za-z0-9_]*/)*[A-Za-z_][A-Za-z0-9_]*', topic):
            p.error(f'Expected an absolute ROS topic without a trailing slash: {topic!r}')

    stamp = datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')
    output = args.output_dir.expanduser().resolve() / f'{args.name or "teleop"}_{stamp}'
    command = build_command(args, output)
    print(f'Recording folder: {output}')
    print('Selected topics (topics appearing later are discovered automatically):')
    for topic in topics_for(args):
        print(f'  {topic}')
    print('\n' + shlex.join(command), flush=True)
    if args.dry_run:
        print('Dry run: no files created and no ROS communication started.')
        return 0

    ros2 = shutil.which('ros2')
    if not ros2:
        print('ros2 not found. Source platform/scripts/connect_husky.bash on the laptop, or /etc/clearpath/setup.bash on the robot.', file=sys.stderr)
        return 1
    if not QOS_FILE.is_file():
        print(f'Missing {QOS_FILE}; keep config/recording_qos.yaml in the module.', file=sys.stderr)
        return 1
    try:
        # Validate installed CLI/plugin support without starting a recorder or ROS node.
        result = subprocess.run([ros2, 'bag', 'record', '--help'], capture_output=True,
                                text=True, timeout=20, check=False)
        if result.returncode or not all(option in result.stdout for option in (
                'mcap', 'zstd_fast', '--topics', '--qos-profile-overrides-path')):
            print('MCAP/Jazzy recorder support is missing. Install:\n'
                  '  sudo apt install ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap', file=sys.stderr)
            print(result.stderr, file=sys.stderr)
            return 1
        if output.exists():
            print(f'Refusing to overwrite an existing recording: {output}', file=sys.stderr)
            return 1
        output.parent.mkdir(parents=True, exist_ok=True)
        free_gib = shutil.disk_usage(output.parent).free / (1024 ** 3)
        if free_gib < 1:
            print(f'Less than 1 GiB free at {output.parent}; choose another --output-dir.', file=sys.stderr)
            return 1
        print(f'Free disk space: {free_gib:.1f} GiB. Stop with Ctrl+C and wait for the recorder to finish.')
        print('Start driving only after the recorder reports subscriptions to the required topics.')
        print('Missing topics are not an error to rosbag: check IMU, GPS, lidar and odometry message counts after recording.')
        print('After stopping: ros2 bag info ' + shlex.quote(str(output)))
        print('Foxglove: Open local file and select the .mcap file(s) inside that folder.', flush=True)
        # Replace this process so Ctrl+C reaches rosbag2 directly and it finalizes its indexes.
        os.execv(ros2, build_command(args, output, ros2))
    except (OSError, subprocess.TimeoutExpired) as error:
        print(f'Cannot start recorder: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
