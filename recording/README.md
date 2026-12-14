# Record teleop runs for Foxglove

Runs on: **laptop or robot** (robot path `~/teleop-recorder`). Commands are run from the repo root (`~/Bamboo Bot`) unless marked as on the Husky.
Files: `nodes/record_teleop.py`, `config/recording_qos.yaml`, `tests/test_record_teleop.py` (`python3 -m unittest discover -v -s recording/tests`).

`record_teleop.py` wraps Jazzy's `ros2 bag record` with the Husky topic list and
MCAP storage. It only records; it does not drive or launch joystick.py. It
records the localization sensors (IMU, GPS, lidar scan) alongside odometry and
commands, for GPS/EKF tuning. It works on the laptop or the Husky; record on the
Husky for outdoor runs. Use the same ROS domain and discovery settings as teleop.

## Laptop workflow

Connect to Netgear Wi-Fi. In one local terminal:

```bash
source platform/scripts/connect_husky.bash
python3 recording/nodes/record_teleop.py --name hallway_01 --output-dir data/bags
```

Wait for rosbag to report subscriptions for commands, odometry, IMU, GPS and
the lidar scan. In another local terminal:

```bash
source platform/scripts/connect_husky.bash
/usr/bin/python3 teleop/nodes/joystick.py
```

Run the joystick setup before starting the recorder if you want its publisher
available immediately. Begin driving after recording has started. End driving,
then press Ctrl+C in the recorder terminal once and let it finish writing.
Its indexes and metadata must be finalized before opening the file.

Recordings are saved in `<output-dir>/<label>_<timestamp>/`. The default is `recording/bags/`; on the laptop pass `--output-dir data/bags` (shown above) so all runs live in one place. The
directory contains `metadata.yaml` and one or more `.mcap` files. Output names
include microseconds; existing folders are never intentionally overwritten.
To select another drive, use `--output-dir /path/to/recordings`.

Preview without ROS, network access, or filesystem writes:

```bash
python3 recording/nodes/record_teleop.py --name test --dry-run
```

## Prefer recording on the Husky for outdoor runs

Recording locally on the Husky keeps the data complete when Wi-Fi drops outdoors,
and lets you add the full lidar point cloud (~6.5 MB/s, too heavy for Wi-Fi):

```bash
python3 nodes/record_teleop.py --name field_01 --extra-topic /a200_0305/sensors/lidar3d_0/points
```

Copy
the `nodes/` and `config/` folders to `~/teleop-recorder` on the Husky:

```bash
ssh robot@192.168.1.2 'mkdir -p /home/robot/teleop-recorder'
scp -r recording/nodes recording/config robot@192.168.1.2:/home/robot/teleop-recorder/
```

In the Husky SSH terminal (use tmux if recording must survive SSH disconnection):

```bash
cd /home/robot/teleop-recorder
source /etc/clearpath/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
export ROS_DISCOVERY_SERVER=127.0.0.1:11811
export ROS_SUPER_CLIENT=TRUE
unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS
python3 recording/nodes/record_teleop.py --name hallway_01 --output-dir data/bags
```

After stopping the recorder, copy the whole run folder back to the laptop:

```bash
scp -r robot@192.168.1.2:/home/robot/teleop-recorder/bags/hallway_01_TIMESTAMP data/bags/
```

Replace `hallway_01_TIMESTAMP` with the actual folder name. The robot still
receives laptop joystick commands through DDS. Recording on the Husky preserves
what it receives, not joystick commands that never reached it over the network.
Keep robot and laptop clocks synchronized for useful cross-machine timestamps.

## Recorded data

- Laptop/user velocity commands and available mux/platform velocity commands.
- Raw and filtered odometry, joint states, emergency/safety stop state, battery,
  diagnostics, and ROS logs.
- Both `/tf` and `/a200_0305/tf`, their `tf_static` topics, and the robot
  description. The QoS file requests retained static transforms/robot description
  even when they were published before recording began.
- IMU: `sensors/imu_0/data`, `mag`, `rpy` (orientation, magnetometer, Euler angles).
- GPS: `sensors/gps_0/fix`, `vel`, `heading`, `time_reference`.
- Lidar: `sensors/lidar3d_0/scan` (single horizontal ring). The point cloud is only
  recorded when added with `--extra-topic`.

Not every listed optional topic will exist. Rosbag continues discovering selected
topics that appear after startup. Presence in the plan does not prove messages
were received. Check `ros2 bag info <run-folder>` after each initial test and
confirm nonzero IMU, GPS, scan, odometry, and command counts. A cached
`ros2 topic list` alone is not enough to establish that sensor data arrives.

Repeating `--extra-topic` adds multiple topics. There is no new PS4 input topic from joystick.py: it publishes
velocity commands directly, so those commands are recorded, while raw local
controller axes/buttons are not.

MCAP uses its internal `zstd_fast` chunk compression, keeping the file
indexed and directly readable by Foxglove; this does not reduce network traffic.
Monitor free disk space during long runs; the startup check only ensures at
least 1 GiB is available and cannot guarantee space for the full recording.

Optional splitting: `--split-size-mb 2048` creates roughly 2 GiB segments. Open
**all segments from the run together** in Foxglove: retained TF/URDF may only be
in the first file on Jazzy, so later files are not guaranteed self-contained.

## Open in Foxglove

Open local file and select the `.mcap` file inside the run directory (or all
segments for a split run). No running ROS installation or Foxglove Bridge is
needed for file viewing.

- Map panel: `/a200_0305/sensors/gps_0/fix` to see the GPS track.
- Plot panel: `/a200_0305/sensors/imu_0/rpy.vector.z` (heading) against odometry yaw.
- Plot panel: `/a200_0305/cmd_vel.twist.linear.x` and
  `/a200_0305/cmd_vel.twist.angular.z`; also plot odometry speed to compare.
- 3D panel: `odom` frame, with `/a200_0305/sensors/lidar3d_0/scan`. Enable the
  `/a200_0305/tf` topics. Robot meshes may require local/package assets that are
  not embedded in a bag.

Open files directly in Foxglove for review. `ros2 bag play` republishes recorded
topics, including velocity commands; do not replay these bags into a live Husky
ROS domain. Use an isolated ROS domain if ROS-level replay is needed.

## Dependencies

On the computer doing the recording, if the script reports missing bag support:

```bash
sudo apt install ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap
```

Use standard `python3` after sourcing ROS. The wrapper itself has only Python
standard-library dependencies. Keep `config/recording_qos.yaml` beside `nodes/` (the script finds it via the module root).

References: [Foxglove ROS 2 recordings](https://docs.foxglove.dev/docs/getting-started/frameworks/ros2),
[rosbag2 Jazzy](https://github.com/ros2/rosbag2/tree/jazzy).
