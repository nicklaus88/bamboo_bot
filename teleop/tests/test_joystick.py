"""Hardware-free checks: /usr/bin/python3 -m unittest discover -v -s teleop/tests"""

import contextlib
import io
import signal
import sys
from pathlib import Path
import types
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'nodes'))
import joystick  # noqa: E402


class DriveTests(unittest.TestCase):
    def test_deadzone_scaling_and_clamping(self):
        info = lambda value: types.SimpleNamespace(value=value, min=0, max=255)
        self.assertEqual(joystick.axis_value(info(128), 0.12), 0)
        self.assertEqual(joystick.axis_value(info(0), 0.12), -1)
        self.assertEqual(joystick.axis_value(info(255), 0.12), 1)
        self.assertEqual(joystick.axis_value(info(300), 0.12), 1)
        self.assertAlmostEqual(joystick.axis_value(info(191.25), 0.12), (0.5 - 0.12) / 0.88)

    def test_neutral_release_required_after_start_and_connection_loss(self):
        gate = joystick.DriveGate()
        self.assertEqual(gate.command(1, 0, True, True), (0, 0))
        self.assertEqual(gate.command(1, 0, False, True), (0, 0))
        self.assertFalse(gate.armed)
        gate.command(0, 0, False, True)
        self.assertEqual(gate.command(1, -0.5, True, True), (1, -0.5))
        self.assertEqual(gate.command(1, 1, False, True), (0, 0))
        self.assertEqual(gate.command(1, 1, True, False), (0, 0))
        self.assertFalse(gate.armed)
        self.assertEqual(gate.command(1, 1, True, True), (0, 0))
        gate.command(0, 0, False, True)
        self.assertEqual(gate.command(-1, 0.5, True, True), (-1, 0.5))

    def test_invalid_axis(self):
        for info in (None, types.SimpleNamespace(min=0, max=0)):
            with self.assertRaises(ValueError):
                joystick.axis_value(info, 0.12)


class DeviceTests(unittest.TestCase):
    def setUp(self):
        self.ec = types.SimpleNamespace(ABS_X=0, ABS_Y=1, BTN_TL=310, EV_ABS=3, EV_KEY=1)

    def device(self, name, product, caps):
        device = Mock()
        device.name = name
        device.info = types.SimpleNamespace(vendor=0x054C, product=product)
        device.capabilities.return_value = caps
        return device

    def test_port_independent_detection_excludes_touchpad_and_closes_devices(self):
        gamepad = self.device('Wireless Controller', 0x09CC, {3: [0, 1], 1: [310]})
        touchpad = self.device('Wireless Controller Touchpad', 0x09CC, {3: [0, 1], 1: [272]})
        keyboard = self.device('Keyboard', 0, {1: [30]})
        devices = {'/dev/input/event87': gamepad, '/dev/input/event2': touchpad,
                   '/dev/input/event4': keyboard}
        evdev = types.SimpleNamespace(ecodes=self.ec, list_devices=lambda: list(devices),
                                      InputDevice=lambda path: devices[path])
        found, denied = joystick.find_controllers(evdev)
        self.assertEqual(found, [gamepad])
        self.assertEqual(denied, [])
        gamepad.close.assert_not_called()
        touchpad.close.assert_called_once()
        keyboard.close.assert_called_once()

    def test_permission_and_hotplug_errors_are_handled(self):
        evdev = types.SimpleNamespace(ecodes=self.ec, list_devices=lambda: ['denied', 'gone'],
                                      InputDevice=Mock(side_effect=[PermissionError(), OSError()]))
        self.assertEqual(joystick.find_controllers(evdev), ([], ['denied']))

    def test_dry_run_never_imports_ros_and_handles_disconnect(self):
        device = Mock()
        device.name = 'Wireless Controller'
        device.path = '/dev/input/event87'
        device.active_keys.side_effect = [[], [310], OSError('unplugged')]
        device.absinfo.side_effect = [
            types.SimpleNamespace(value=128, min=0, max=255),
            types.SimpleNamespace(value=128, min=0, max=255),
            types.SimpleNamespace(value=0, min=0, max=255),
            types.SimpleNamespace(value=128, min=0, max=255),
        ]
        clock = [0.0]
        handlers = {}

        def register(sig, handler):
            old = handlers.get(sig)
            handlers[sig] = handler
            return old

        def sleep(seconds):
            clock[0] += seconds
            if clock[0] >= 0.11:
                handlers[signal.SIGINT](signal.SIGINT, None)

        output = io.StringIO()
        with patch.dict(sys.modules, {'evdev': types.SimpleNamespace(ecodes=self.ec), 'rclpy': None}), \
                patch.object(joystick, 'find_controllers', return_value=([device], [])), \
                patch.object(joystick.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(joystick.time, 'sleep', side_effect=sleep), \
                patch.object(joystick.signal, 'signal', side_effect=register), \
                contextlib.redirect_stdout(output):
            self.assertEqual(joystick.main(['--dry-run']), 0)
        self.assertIn('Controller lost', output.getvalue())
        device.close.assert_called_once()

    def test_ros_commands_stamps_stale_odom_stop_and_shutdown(self):
        device = Mock()
        device.name, device.path = 'Wireless Controller', '/dev/input/event87'
        tick = [0]
        device.active_keys.side_effect = lambda: [] if tick[0] == 0 else [310]
        device.absinfo.side_effect = lambda code: types.SimpleNamespace(
            min=0, max=255, value=0 if tick[0] > 0 and code == self.ec.ABS_Y else 128)
        node = Mock()
        node.get_clock.return_value.now.return_value.to_msg.return_value = 'fresh stamp'
        publisher = node.create_publisher.return_value
        publisher.get_subscription_count.return_value = 1
        ros = types.ModuleType('rclpy')
        ros.init = Mock()
        ros.create_node = Mock(return_value=node)
        ros.ok = Mock(return_value=True)
        ros.shutdown = Mock()

        def spin_once(_node, timeout_sec):
            if tick[0] == 0:
                callback = node.create_subscription.call_args.args[2]
                callback(None)

        ros.spin_once = Mock(side_effect=spin_once)
        clock = [0.0]
        handlers = {}

        def register(sig, handler):
            old = handlers.get(sig)
            handlers[sig] = handler
            return old

        def sleep(_seconds):
            tick[0] += 1
            clock[0] += 0.6
            if tick[0] == 3:
                handlers[signal.SIGTERM](signal.SIGTERM, None)

        def message():
            return types.SimpleNamespace(header=types.SimpleNamespace(stamp=None), twist=types.SimpleNamespace(
                linear=types.SimpleNamespace(x=0.0), angular=types.SimpleNamespace(z=0.0)))

        modules = {
            'evdev': types.SimpleNamespace(ecodes=self.ec), 'rclpy': ros,
            'rclpy.qos': types.SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock(),
                                               DurabilityPolicy=Mock(), qos_profile_sensor_data=Mock()),
            'rclpy.signals': types.SimpleNamespace(SignalHandlerOptions=Mock()),
            'geometry_msgs.msg': types.SimpleNamespace(TwistStamped=message),
            'nav_msgs.msg': types.SimpleNamespace(Odometry=Mock()),
        }
        with patch.dict(sys.modules, modules), \
                patch.object(joystick, 'find_controllers', return_value=([device], [])), \
                patch.object(joystick.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(joystick.time, 'sleep', side_effect=sleep), \
                patch.object(joystick.signal, 'signal', side_effect=register), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(joystick.main([]), 0)
        messages = [call.args[0] for call in publisher.publish.call_args_list]
        self.assertEqual([m.twist.linear.x for m in messages[:3]], [0.0, 0.3, 0.0])
        self.assertTrue(all(m.twist.linear.x == 0 for m in messages[3:]))
        self.assertTrue(all(m.header.stamp == 'fresh stamp' for m in messages))
        self.assertEqual(node.create_publisher.call_args.args[1], '/a200_0305/cmd_vel')
        device.close.assert_called_once()
        node.destroy_node.assert_called_once()
        ros.shutdown.assert_called_once()


if __name__ == '__main__':
    unittest.main()
