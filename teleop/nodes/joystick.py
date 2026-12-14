#!/usr/bin/env python3
"""Laptop PS4 teleoperation for ROS 2 Jazzy; see teleop/README.md."""

import argparse
import math
import signal
import sys
import time


def axis_value(info, deadzone):
    """Normalize evdev's reported axis range, then rescale outside deadzone."""
    if info is None or info.max <= info.min:
        raise ValueError('Controller reported an invalid stick axis range')
    value = max(-1.0, min(1.0, 2 * (info.value - info.min) / (info.max - info.min) - 1))
    if abs(value) <= deadzone:
        return 0.0
    return math.copysign((abs(value) - deadzone) / (1 - deadzone), value)


class DriveGate:
    """Require neutral + released deadman after startup or loss of readiness."""

    def __init__(self):
        self.armed = False

    def command(self, forward, turn, held, ready):
        if not ready:
            self.armed = False
        elif not held and forward == 0 and turn == 0:
            self.armed = True
        if not ready or not self.armed or not held:
            return 0.0, 0.0
        return forward, turn


def find_controllers(evdev, name_filter=None):
    """Scan by identity/capabilities, never by event number or USB port."""
    candidates = []
    denied = []
    ec = evdev.ecodes
    for path in sorted(evdev.list_devices()):
        device = None
        try:
            device = evdev.InputDevice(path)
            name = device.name.lower()
            recognized = (
                device.info.vendor == 0x054C
                and device.info.product in (0x05C4, 0x09CC, 0x0BA0)
            ) or any(word in name for word in ('dualshock', 'ps4', 'wireless controller'))
            if name_filter:
                recognized = name_filter.lower() in name
            caps = device.capabilities(absinfo=False)
            if (recognized and {ec.ABS_X, ec.ABS_Y}.issubset(caps.get(ec.EV_ABS, []))
                    and ec.BTN_TL in caps.get(ec.EV_KEY, [])):
                candidates.append(device)
                device = None
        except PermissionError:
            denied.append(path)
        except OSError:
            pass  # A device can disappear during enumeration.
        finally:
            if device is not None:
                device.close()
    return candidates, denied


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dry-run', action='store_true', help='Print commands; do not initialize ROS or publish')
    p.add_argument('--list-controllers', action='store_true', help='List detected controllers and exit')
    p.add_argument('--controller-name', help='Select by case-insensitive device name substring (also supports clones)')
    p.add_argument('--topic', default='/a200_0305/cmd_vel')
    p.add_argument('--odom-topic', default='/a200_0305/platform/odom')
    p.add_argument('--max-linear', type=float, default=0.3, help='Maximum speed in m/s (default: 0.3)')
    p.add_argument('--max-angular', type=float, default=0.6, help='Maximum turn rate in rad/s (default: 0.6)')
    p.add_argument('--deadzone', type=float, default=0.12)
    p.add_argument('--odom-timeout', type=float, default=1.0, help='Stop if no odometry arrives for this many seconds')
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    for name in ('max_linear', 'max_angular', 'odom_timeout'):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            p.error(f'--{name.replace("_", "-")} must be finite and positive')
    if not math.isfinite(args.deadzone) or not 0 <= args.deadzone < 1:
        p.error('--deadzone must be in [0, 1)')
    try:
        import evdev
    except ImportError:
        print('Missing evdev. Install: sudo apt install python3-evdev', file=sys.stderr)
        return 1

    if args.list_controllers:
        devices, denied = find_controllers(evdev, args.controller_name)
        for device in devices:
            print(f'{device.name} | {device.path} | physical: {device.phys}')
            device.close()
        if not devices:
            print('No matching readable PS4 controllers. Plug one in or use --controller-name.')
        if denied:
            print('Unreadable input devices; check your local session device permissions.', file=sys.stderr)
        return 0 if devices else 1

    node = publisher = ros = None
    last_odom = [float('-inf')]
    if not args.dry_run:
        try:
            import rclpy as ros
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
            from rclpy.signals import SignalHandlerOptions
            from geometry_msgs.msg import TwistStamped
            from nav_msgs.msg import Odometry
        except ImportError:
            print('ROS dependencies missing. Source platform/scripts/connect_husky.bash and use /usr/bin/python3.', file=sys.stderr)
            return 1
        # Keep ROS alive on SIGINT/SIGTERM until the final stop messages are sent.
        ros.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = ros.create_node('laptop_ps4_teleop')
        publisher = node.create_publisher(
            TwistStamped, args.topic,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))
        node.create_subscription(Odometry, args.odom_topic,
                                 lambda _: last_odom.__setitem__(0, time.monotonic()),
                                 qos_profile_sensor_data)

    def publish(linear, angular):
        if publisher is not None:
            message = TwistStamped()
            message.header.stamp = node.get_clock().now().to_msg()
            message.twist.linear.x = linear
            message.twist.angular.z = angular
            publisher.publish(message)

    running = True

    def stop_requested(_signum, _frame):
        nonlocal running
        running = False

    old_handlers = {sig: signal.signal(sig, stop_requested) for sig in (signal.SIGINT, signal.SIGTERM)}
    device = None
    gate = DriveGate()
    next_scan = next_report = 0.0
    old_status = None
    print('DRY RUN: no ROS commands will be sent.' if args.dry_run else f'Publishing TwistStamped to {args.topic}')
    print('Hold L1 to drive. Left stick: up/down = forward/reverse, left/right = turn.')
    print('Release L1 and center the stick to arm. Ctrl+C exits.')
    try:
        while running and (ros is None or ros.ok()):
            start = time.monotonic()
            if node is not None:
                ros.spin_once(node, timeout_sec=0)
            status = 'Waiting for controller'
            if device is None and start >= next_scan:
                next_scan = start + 1
                devices, denied = find_controllers(evdev, args.controller_name)
                if len(devices) == 1:
                    device = devices[0]
                    gate.armed = False
                    print(f'Connected: {device.name} ({device.path})', flush=True)
                else:
                    for candidate in devices:
                        candidate.close()
                    if len(devices) > 1:
                        status = 'Multiple controllers: select a unique --controller-name; motion disabled'
                    elif denied:
                        status = 'No readable controller: check input permissions or plug in the PS4 controller'
            linear = angular = 0.0
            if device is not None:
                try:
                    # Query current kernel state each tick, rather than replaying buffered events.
                    # This also detects unplugging without depending on changing axis values.
                    keys = device.active_keys()
                    forward = -axis_value(device.absinfo(evdev.ecodes.ABS_Y), args.deadzone)
                    turn = -axis_value(device.absinfo(evdev.ecodes.ABS_X), args.deadzone)
                    ready = args.dry_run or (
                        start - last_odom[0] <= args.odom_timeout
                        and publisher.get_subscription_count() > 0)
                    linear, angular = gate.command(forward, turn, evdev.ecodes.BTN_TL in keys, ready)
                    linear *= args.max_linear
                    angular *= args.max_angular
                    status = ('Waiting for fresh odometry and a command subscriber' if not ready else
                              'Ready' if gate.armed else 'Release L1 and center the stick to arm')
                except (OSError, ValueError) as error:
                    print(f'Controller lost: {error}', flush=True)
                    device.close()
                    device = None
                    gate.armed = False
                    status = 'Waiting for controller'
            # Zero commands are sent while idle too, so this process owns its cmd_vel input.
            publish(linear, angular)
            if status != old_status:
                print(status, flush=True)
                old_status = status
            if args.dry_run and start >= next_report:
                print(f'linear.x={linear:+.3f} m/s  angular.z={angular:+.3f} rad/s', flush=True)
                next_report = start + 0.25
            time.sleep(max(0, 1 / 30 - (time.monotonic() - start)))
    finally:
        if device is not None:
            device.close()
        if node is not None:
            try:
                for _ in range(6):
                    if not ros.ok():
                        break
                    publish(0.0, 0.0)
                    ros.spin_once(node, timeout_sec=0)
                    time.sleep(1 / 30)
            finally:
                node.destroy_node()
                if ros.ok():
                    ros.shutdown()
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        print(f'Teleoperation failed: {error}', file=sys.stderr)
        sys.exit(1)
