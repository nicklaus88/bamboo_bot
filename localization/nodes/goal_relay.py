#!/usr/bin/env python3
"""Ad-hoc navigation goals from the laptop GUI (Lichtblick) to Nav2, with safety checks.

Run ON THE ROBOT next to the localization stack and Nav2 (its clock stamps the goals, so the
laptop's clock does not matter). It never publishes velocity commands; its only effect on the
robot is the NavigateToPose action.

Inputs (all under /a200_0305/):
  gui/goal_map   geometry_msgs/PoseStamped  goal clicked in the 3D panel (frame map)
  gui/goal_gps   sensor_msgs/NavSatFix      goal typed as latitude/longitude (other fields ignored)
  gui/cancel     std_msgs/String            cancel the current goal (any text)
(NavSatFix and String, not GeoPoint and Empty: Lichtblick's Publish panel only knows schemas
that some advertised topic already uses, and gps_0/fix and gui/status always exist.)
Outputs:
  gui/status     std_msgs/String            one-line status, 1 Hz and on every event
  gui/goal        geometry_msgs/PoseStamped        the goal last sent to Nav2
  gui/goal_marker visualization_msgs/MarkerArray   3D panel: column + label at the goal, green while
                                                   navigating, grey reached/cancelled, red failed,
                                                   orange = test-mode run ended (expected)
  gui/goal_fix    sensor_msgs/NavSatFix            the goal's lat/lon, for the Map panel
Clicks may come in any TF frame (e.g. base_link when the 3D panel follows the robot); they are
transformed into map. Run with -r /tf:=tf -r /tf_static:=tf_static (Clearpath's namespaced TF).

A goal is sent only if: the GPS heading is initialised and fresh, the GPS has a fix, and the
goal is within max_goal_distance (45 m: half the global costmap) of the robot. Lat/lon goals go through navsat_transform's
fromLL; every goal faces along the robot->goal line. A new goal preempts the running one
(Nav2 preemption); gui/cancel stops it. nav2/mode "test" makes every goal a dry run.
"""
import math
import time

import rclpy
import rclpy.executors
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from robot_localization.srv import FromLL, ToLL
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
RESULT = {GoalStatus.STATUS_SUCCEEDED: 'reached', GoalStatus.STATUS_CANCELED: 'cancelled',
          GoalStatus.STATUS_ABORTED: 'FAILED (aborted)'}


class GoalRelay(Node):
    def __init__(self):
        super().__init__('goal_relay')
        self.max_distance = self.declare_parameter('max_goal_distance', 45.0).value  # m: Nav2's 100 m rolling global costmap
        self.max_gps_sd = self.declare_parameter('max_gps_sd', 2.0).value  # m: worse GPS cannot hold a goal
        self.heading = None  # (receive time, sd deg)
        self.fix = None  # (receive time, ok, sd m)
        self.pose = None  # (x, y) in map
        self.mode = None
        self.goal_handle = None  # current goal handle
        self.nav = 'idle'
        self.status_pub = self.create_publisher(String, 'gui/status', LATCHED)
        self.goal_pub = self.create_publisher(PoseStamped, 'gui/goal', LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, 'gui/goal_marker', LATCHED)
        self.goal_fix_pub = self.create_publisher(NavSatFix, 'gui/goal_fix', LATCHED)
        self.goal_xy = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.to_ll = self.create_client(ToLL, 'toLL')
        self.from_ll = self.create_client(FromLL, 'fromLL')
        self.action = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(Imu, 'gps_heading/imu', self.on_heading, 10)
        self.create_subscription(NavSatFix, 'sensors/gps_0/fix', self.on_fix, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odometry/global', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, 'nav2/mode', lambda m: setattr(self, 'mode', m.data), LATCHED)
        self.create_subscription(PoseStamped, 'gui/goal_map', self.on_goal_map, 10)
        self.create_subscription(NavSatFix, 'gui/goal_gps', self.on_goal_gps, 10)
        self.create_subscription(String, 'gui/cancel', self.on_cancel, 10)
        self.create_timer(1.0, self.publish_status)
        self.event('ready for goals')

    # --- inputs -------------------------------------------------------------------------
    def on_heading(self, m):
        self.heading = (time.monotonic(), math.degrees(math.sqrt(max(0.0, m.orientation_covariance[8]))))

    def on_fix(self, m):
        ok = m.status.status >= NavSatStatus.STATUS_FIX and not math.isnan(m.latitude)
        self.fix = (time.monotonic(), ok, math.sqrt(max(0.0, m.position_covariance[0])))

    def on_odom(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_goal_map(self, m):
        frame = m.header.frame_id.lstrip('/') or 'map'
        x, y = m.pose.position.x, m.pose.position.y
        if frame != 'map':
            try:  # latest transform: the click's stamp is the laptop clock
                t = self.tf.lookup_transform('map', frame, rclpy.time.Time())
            except Exception as e:  # noqa: BLE001 - any TF failure means we cannot place the goal
                return self.event(f'goal REJECTED: no transform map <- {frame} ({type(e).__name__})')
            tr, q = t.transform.translation, t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            x, y = tr.x + math.cos(yaw) * x - math.sin(yaw) * y, tr.y + math.sin(yaw) * x + math.cos(yaw) * y
        self.send(x, y, 'clicked')

    def on_goal_gps(self, m):
        if not (math.isfinite(m.latitude) and math.isfinite(m.longitude)) or (m.latitude == 0 and m.longitude == 0):
            return self.event('goal REJECTED: latitude/longitude missing (fill in both fields)')
        if not self.from_ll.service_is_ready():
            return self.event('goal REJECTED: fromLL unavailable (localization not running?)')
        req = FromLL.Request()
        req.ll_point.latitude, req.ll_point.longitude = m.latitude, m.longitude
        label = f'GPS {m.latitude:.6f}, {m.longitude:.6f}'
        self.from_ll.call_async(req).add_done_callback(
            lambda f: self.send(f.result().map_point.x, f.result().map_point.y, label)
            if f.result() is not None else self.event(f'goal REJECTED: fromLL failed for {label}'))

    def on_cancel(self, _):
        if self.goal_handle is None:
            return self.event('nothing to cancel')
        self.goal_handle.cancel_goal_async()
        self.event('cancel requested')

    # --- checks and sending -------------------------------------------------------------
    def not_ready(self):
        now = time.monotonic()
        if self.heading is None or now - self.heading[0] > 1.0:
            return 'heading not initialised (drive straight a few seconds)'
        if self.fix is None or now - self.fix[0] > 3.0 or not self.fix[1]:
            return 'no GPS fix'
        if self.fix[2] > self.max_gps_sd:
            return (f'GPS too poor (±{self.fix[2]:.1f} m, need ±{self.max_gps_sd:.0f} m): '
                    'wait in the open, away from buildings')
        if self.pose is None:
            return 'no odometry/global (localization not running?)'
        if not self.action.server_is_ready():
            return 'Nav2 navigate_to_pose not available (Nav2 not running?)'
        return None

    def send(self, x, y, label):
        problem = self.not_ready()
        if problem:
            return self.event(f'goal REJECTED: {problem}')
        dx, dy = x - self.pose[0], y - self.pose[1]
        dist = math.hypot(dx, dy)
        if dist > self.max_distance:
            return self.event(f'goal REJECTED: {dist:.0f} m away (limit {self.max_distance:.0f} m)')
        yaw = math.atan2(dy, dx)
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = x, y
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_pub.publish(goal)
        self.goal_xy = (x, y)
        self.show_goal('navigating', (0.1, 0.8, 0.2))
        self.publish_goal_fix(x, y)
        dry = ' DRY RUN (test mode, robot will not move)' if self.mode == 'test' else ''
        self.event(f'sending {label} goal: map ({x:.1f}, {y:.1f}), {dist:.1f} m away{dry}')
        self.action.send_goal_async(NavigateToPose.Goal(pose=goal), feedback_callback=self.on_feedback) \
            .add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        handle = future.result()
        if not handle.accepted:
            return self.event('goal REJECTED by Nav2')
        self.goal_handle = handle
        self.nav = 'navigating'
        handle.get_result_async().add_done_callback(lambda f, h=handle: self.on_result(h, f))

    def on_feedback(self, msg):
        fb = msg.feedback
        self.nav = f'navigating, {fb.distance_remaining:.1f} m left, {fb.number_of_recoveries} recoveries'

    def on_result(self, handle, future):
        if handle is not self.goal_handle:  # an older, preempted goal
            return
        r = future.result()
        msg = RESULT.get(r.status, f'ended with status {r.status}')
        if r.result.error_code:
            msg += f', error {r.result.error_code} {r.result.error_msg}'.rstrip()
        self.goal_handle = None
        self.nav = 'idle'
        failed = r.status == GoalStatus.STATUS_ABORTED
        if failed and self.mode == 'test':  # wheels never move, so Nav2 always gives up: not a fault
            msg = 'ended: aborted as expected in TEST mode (no motion, so Nav2 sees no progress)'
            self.show_goal('test run ended', (1.0, 0.6, 0.0))
        else:
            self.show_goal('FAILED' if failed else RESULT.get(r.status, 'ended'),
                           (0.9, 0.1, 0.1) if failed else (0.6, 0.6, 0.6))
        self.event(f'goal {msg}')

    # --- goal display -------------------------------------------------------------------
    def show_goal(self, state, rgb):
        x, y = self.goal_xy
        col = Marker(ns='goal', id=0, type=Marker.CYLINDER, action=Marker.ADD)
        col.pose.position.x, col.pose.position.y, col.pose.position.z = x, y, 0.75
        col.pose.orientation.w = 1.0
        col.scale.x, col.scale.y, col.scale.z = 0.8, 0.8, 1.5
        col.color.r, col.color.g, col.color.b, col.color.a = *rgb, 0.7
        text = Marker(ns='goal', id=1, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y, 2.0
        text.pose.orientation.w = 1.0
        text.scale.z = 0.8
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        text.text = f'GOAL ({state})'
        for mk in (col, text):
            mk.header.frame_id = 'map'
            mk.header.stamp = self.get_clock().now().to_msg()
        self.marker_pub.publish(MarkerArray(markers=[col, text]))

    def publish_goal_fix(self, x, y):
        if not self.to_ll.service_is_ready():
            return
        req = ToLL.Request()
        req.map_point.x, req.map_point.y = x, y

        def done(f):
            if f.result() is None:
                return
            fix = NavSatFix()
            fix.header.frame_id = 'map'
            fix.header.stamp = self.get_clock().now().to_msg()
            fix.status.status = NavSatStatus.STATUS_FIX
            fix.latitude, fix.longitude = f.result().ll_point.latitude, f.result().ll_point.longitude
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            self.goal_fix_pub.publish(fix)
        self.to_ll.call_async(req).add_done_callback(done)

    # --- status -------------------------------------------------------------------------
    def event(self, text):
        self.get_logger().info(text)
        self.last_event = text
        self.publish_status()

    def publish_status(self):
        now = time.monotonic()
        mode = {'test': 'TEST MODE (no motion)', 'drive': 'DRIVE MODE'}.get(self.mode, 'mode unknown')
        h = f'heading ±{self.heading[1]:.0f}°' if self.heading and now - self.heading[0] < 1.0 else 'heading NOT SET'
        f = (f'GPS ±{self.fix[2]:.1f} m' if self.fix[1] else 'GPS NO FIX') if self.fix and now - self.fix[0] < 3.0 \
            else 'GPS silent'
        self.status_pub.publish(String(data=f'{mode} | {h} | {f} | {self.nav} | {self.last_event}'))


def main():
    rclpy.init()
    try:
        rclpy.spin(GoalRelay())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
