# Husky IMU and TF investigation — November 17, 2026

## Results

The Husky (a200-0305) has a physically installed CH Robotics CHR-UM6R2 IMU. Its ROS driver is installed and successfully publishes IMU readings when launched manually. It was absent from the inspected robot configuration and TF tree. The remaining work is to add a consistent mounting transform and integrate driver startup into the robot configuration.

The robot is on Netgear Wi-Fi and is accessed with `ssh robot@192.168.1.2`. Earlier laptop ping and SSH attempts timed out; subsequent checks and driver tests were performed by the user on the robot through SSH.

## Hardware identification

USB enumeration showed an FTDI serial interface explicitly labeled for the IMU:

```text
/dev/serial/by-id/usb-FTDI_Clearpath_Robotics__imu_FTH7IB1P-if00-port0
  -> /dev/ttyUSB0
```

A second FTDI interface labeled GPS mapped to `/dev/ttyUSB2`. The user physically identified the IMU as a CHR-UM6R2, confirming what the USB label suggested. The FTDI interface is the serial connection; its presence alone would not have established sensor health.

Initially there were no IMU topics and nothing held the IMU serial port open. A manual driver launch subsequently produced data, confirming communication with the sensor.

Use the persistent `/dev/serial/by-id/` path in configuration because `/dev/ttyUSB0` numbering can change.

## Manual driver test

The user successfully ran:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run umx_driver um6_driver --ros-args \
  -p port:=/dev/ttyUSB0 \
  -p frame_id:=imu_link
```

An explicit version using the persistent port and coordinate conversion is:

```bash
ros2 run umx_driver um6_driver --ros-args \
  -p port:=/dev/serial/by-id/usb-FTDI_Clearpath_Robotics__imu_FTH7IB1P-if00-port0 \
  -p frame_id:=imu_link \
  -p tf_ned_to_enu:=true
```

Run only one driver instance against the port. Leave it running while checking data in a second SSH terminal with the same ROS environment:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list -t | grep 'sensor_msgs/msg/Imu'
timeout 15s ros2 topic echo /imu/data \
  sensor_msgs/msg/Imu --once --qos-reliability best_effort
ros2 topic hz /imu/data
```

Use the actual topic name if it differs. Receiving measurements confirms publication; a publisher count alone does not prove measurements are arriving.

## Axes and NED-to-ENU conversion

The user described the housing axes relative to the robot:

| Housing axis | Robot direction | Standard base_link axis |
|---|---|---|
| +X | Up | +Z |
| +Y | Right | -Y |
| +Z | Forward | +X |

NED means North-East-Down; ENU means East-North-Up. The coordinate conversion swaps X and Y and reverses Z:

```text
(x, y, z) -> (y, x, -z)
```

The stationary acceleration tests were consistent with this conversion:

| Driver setting | X (m/s²) | Y (m/s²) | Z (m/s²) |
|---|---:|---:|---:|
| tf_ned_to_enu=false | 10.0454 | -0.0395 | 0.8641 |
| tf_ned_to_enu=true | 0.0000 | 10.1245 | -0.7455 |

These were different samples, so exact magnitudes differ. The launch that omitted the parameter gave the same axis pattern as explicit `true`, consistent with conversion already being enabled by default. The installed default was not independently recorded with `ros2 param get`.

With conversion disabled, the dominant positive X acceleration agrees with the housing's X axis pointing upward, assuming a stationary, approximately level robot. With conversion enabled, the housing description implies the published axes are +X right, +Y up, and +Z backward.

The corresponding mounting rotations from the IMU frame into `base_link`, conditional on the reported housing axes and observed vector mapping, are:

| Published frame convention | Roll | Pitch | Yaw |
|---|---:|---:|---:|
| Unconverted (false) | 0 | -π/2 | π |
| Converted (true) | π/2 | 0 | -π/2 |

The earlier alternative `(π, -π/2, 0)` is equivalent to `(0, -π/2, π)`. Do not apply the housing rotation unchanged to converted measurements. Gravity alone does not verify the horizontal axes; a rotation/tilt test remains useful before localization integration. Orientation quaternion behavior should also be verified against the installed driver before fusion.

The orientation quaternion in an IMU message is the sensor's estimated attitude relative to its reference coordinate system. It is not a direct measurement of the fixed mounting rotation relative to the chassis.

## TF graph diagnosis

The initial PDFs contained only “No tf data received.” The saved robot topic list used namespaced TF topics:

```text
/a200_0305/tf
/a200_0305/tf_static
```

The following remapping allowed `view_frames` to receive the robot transforms:

```bash
ros2 run tf2_tools view_frames --ros-args \
  -r /tf:=/a200_0305/tf \
  -r /tf_static:=/a200_0305/tf_static
```

The newest inspected graph, `frames_2026-10-21_00.48.49.pdf`, successfully showed:

- `odom -> base_link` at approximately 42 Hz.
- Wheel transforms at approximately 11.5 Hz.
- Static bumper, top-plate, mounting, and other chassis frames.
- No `imu_link` connection.

The older-looking filenames reflect the robot's incorrect clock; the user confirmed the PDFs were newly generated. Clock synchronization still needs attention because differing laptop and robot timestamps can cause TF lookup and sensor-fusion problems.

An IMU message containing `header.frame_id: imu_link` labels its measurements. It does not publish a TF transform or establish the sensor's location. The driver’s successful publication therefore does not automatically add the IMU to the TF tree.

The existing `inertial_link` stores chassis mass/inertia information and should not be mistaken for the IMU sensor frame.

To query a mounting transform once configured, use actual frame names and the robot's TF topics:

```bash
ros2 run tf2_ros tf2_echo base_link imu_link --ros-args \
  -r /tf:=/a200_0305/tf \
  -r /tf_static:=/a200_0305/tf_static
```

Topic namespaces and frame IDs are separate: the graph's chassis frame is `base_link`, even though its transforms travel over namespaced topics.

## Downloaded Husky model as a reference

The downloaded `husky.urdf.xacro` contains both mounting arguments and an actual fixed joint using them:

```xml
<xacro:arg name="imu_xyz" default="$(optenv HUSKY_IMU_XYZ 0.19 0 0.149)"/>
<xacro:arg name="imu_rpy" default="$(optenv HUSKY_IMU_RPY 0 -1.5708 3.1416)"/>
<xacro:arg name="imu_parent" default="$(optenv HUSKY_IMU_PARENT base_link)"/>

<link name="imu_link"/>
<joint name="imu_joint" type="fixed">
  <origin xyz="$(arg imu_xyz)" rpy="$(arg imu_rpy)"/>
  <parent link="$(arg imu_parent)"/>
  <child link="imu_link"/>
</joint>
```

Its intended IMU position is 0.190 m forward, centered laterally, and 0.149 m above `base_link`. Both this file and the local ROS 2 A200 model define `base_link` at the center of the robot's bottom plate. This places the reference location inside the chassis, consistent with the reported installation. Treat it as the model reference rather than an independently measured sensor origin. Environment variables can override these defaults.

The downloaded and local ROS 2 base models agree on a 0.512 m wheelbase and 0.555 m wheel track. The downloaded model also specifies a chassis height of 0.2475 m and wheel radius of 0.1651 m.

The user intends to retain the reference chassis geometry and IMU location while changing the sensors to match the actual robot. Saved notes describe a ZED camera facing right and a GPS at the back-right corner. The separate local generated configuration instead contains RealSense, Hokuyo, and Velodyne definitions and uses placeholder serial a200-0000. It should not be treated as the authoritative physical sensor inventory of a200-0305.

The downloaded Xacro depends on other `husky_description` files and meshes. It is a reference, not a standalone drop-in replacement for the current ROS 2 description.

## Remaining work

1. Choose an explicit driver coordinate-conversion setting and match the mounting rotation to the published axes; verify with controlled motion and orientation checks.
2. Add the IMU mounting transform and automatic driver launch through the robot's ROS 2 configuration. Ensure the TF child frame exactly matches the message header.
3. Avoid publishing duplicate transforms for the same child frame.
4. Confirm camera, GPS, and any other installed sensors, then model their actual mounting positions and orientations.
5. Correct and synchronize robot and laptop clocks.
6. Regenerate the TF graph, verify `base_link -> imu_link`, and check transformed measurements before enabling IMU fusion.

No robot configuration, driver startup service, or TF publisher was modified during this write-up.

## References

- [Clearpath ROS 2 IMU configuration](https://docs.clearpathrobotics.com/docs/ros/config/yaml/sensors/imu/)
- [Clearpath UM6 launch implementation](https://github.com/clearpathrobotics/clearpath_robot/blob/jazzy/clearpath_sensors/launch/chrobotics_um6.launch.py)
- Local reference: `husky.urdf.xacro`
- Local hardware and geometry notes: `platform/docs/husky_info_geometry.txt`
- Working TF graph: `frames_2026-10-21_00.48.49.pdf`
