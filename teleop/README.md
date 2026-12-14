# Laptop PS4 teleoperation

Runs on: **laptop**. Commands below are run from the repo root (`~/Bamboo Bot`).
Files: `nodes/joystick.py` (teleop node), `tests/test_joystick.py` (hardware-free tests:
`/usr/bin/python3 -m unittest discover -v -s teleop/tests`).

Install the Linux controller dependency once:

```bash
sudo apt install python3-evdev
```

Connect the PS4 controller with a USB **data** cable. Check detection and controls:

```bash
/usr/bin/python3 teleop/nodes/joystick.py --list-controllers
/usr/bin/python3 teleop/nodes/joystick.py --dry-run
```

Dry run does not initialize ROS or publish commands. Release L1 and center the
left stick, then hold L1 and move it. Up is forward, down is reverse; left and
right turn the robot in that direction. Release L1 to stop. Ctrl+C exits.

To drive, connect the laptop to the Netgear main Wi-Fi and run:

```bash
source platform/scripts/connect_husky.bash
/usr/bin/python3 teleop/nodes/joystick.py
```

The script finds the controller by identity and Linux gamepad capabilities on
every reconnect; it does not depend on USB port, `/dev/input/js0`, or event
number. It excludes touchpad/motion-sensor input devices. If multiple gamepads
match, it waits for a unique choice; use `--controller-name 'name substring'` to
select one. This option also permits compatible third party controllers. Two
controllers with identical names must be reduced to one connected controller.

Defaults are 0.3 m/s maximum linear speed, 0.6 rad/s maximum turn rate, 12% stick
deadzone, and 30 Hz commands. Adjust speeds explicitly if needed:

```bash
/usr/bin/python3 teleop/nodes/joystick.py --max-linear 0.2 --max-angular 0.4
```

The ROS message is `geometry_msgs/msg/TwistStamped` on `/a200_0305/cmd_vel`, the
documented user command input for Clearpath Jazzy. It does not bypass the robot
command mux through `platform/cmd_vel`. Each message gets a fresh ROS timestamp.
Live `/a200_0305/platform/odom` received within one second and at least one
command subscriber are required to enable motion. Use `--odom-timeout` to tune
this threshold if your odometry intentionally runs more slowly. These checks
establish connectivity, not that the motors are enabled or commands accepted.

Startup, unplugging, or loss of ROS readiness disarms motion. After reconnecting,
release L1 and center the stick before holding L1 again. The script sends zeros
on deadman release, disconnect, stale odometry, and normal Ctrl+C/SIGTERM exit.
It continuously publishes zeros while idle, so exit this program before using
another publisher on the same command input. Do not run competing teleoperators.

A laptop cannot deliver a stop through a broken Wi-Fi link or after a process
crash/SIGKILL. The robot must have a working command timeout; confirm that it
stops on command loss before relying on remote control. Keep the physical stop
accessible and test initially with the wheels clear of the ground. No physical
robot motion was tested during implementation.

## Troubleshooting

- Missing `rclpy`/message imports: source the connection script and use the system
  `/usr/bin/python3`, rather than a virtual environment without ROS packages.
- No readable controller: check USB cable, desktop session permissions, and
  `ls -l /dev/input/by-id/*event-joystick`. Prefer desktop/session device access.
  If your system requires `sudo usermod -aG input "$USER"`, log out and back in;
  this group also grants access to other input devices. Do not run ROS as root.
- No matching controller: provide the output of `--list-controllers` and
  `cat /proc/bus/input/devices`; a third party PS4-compatible device may need
  `--controller-name` and mapping verification in dry run.
- Waiting for ROS: check `ros2 topic info /a200_0305/cmd_vel --verbose` and
  `ros2 topic hz /a200_0305/platform/odom`. Check the connection guide's firewall
  instructions if topics appear but messages do not arrive.
- Commands appear but no movement: inspect the robot's emergency/safety stops
  and command mux configuration; do not bypass those stops.

References: [Clearpath Jazzy platform API](https://docs.clearpathrobotics.com/docs/ros/api/platform_api/),
[Linux gamepad mapping](https://docs.kernel.org/input/gamepad.html),
[python-evdev API](https://python-evdev.readthedocs.io/en/latest/apidoc.html).
