#!/usr/bin/env python3
"""True (ENU) heading for the Husky from GPS motion, without a magnetometer.

The UM6 heading is unusable (magnetometer distorted), so this node estimates the offset
between the local odometry yaw (wheels + gyro) and true heading from the GPS receiver's
Doppler course (gps/vel). Doppler course is far steadier than the course between GPS
positions, whose slow wander biases it by 10-25 deg at walking speed.

* Whenever the robot drives straight (after `settle_time` s without turning, because the
  receiver's course lags after a turn), each `window` s of course samples gives one
  measurement of the offset.
* Measurements are blended with a 1-D Kalman filter: slow, noisy windows count less, and
  the offset may drift (gyro bias) between measurements.
* It publishes odom yaw + offset as an absolute heading on gps_heading/imu; ekf_global
  fuses it, so the global heading keeps being corrected while driving.

It also pins the map frame: at the first GPS fix it calls navsat_transform's `datum`
service with heading 0, so map = east/north (ENU) with its origin at that fix. Start the
stack while the robot is stationary, so the robot is at the map origin then.

TEST ONLY: parameter manual_heading_deg (ENU: 0 = east, 90 = north) skips the driving step
and assumes the robot faces that way at startup, so a parked robot can test the waypoint
pipeline. Doppler updates still apply if it then drives.

Inputs : gps/fix (NavSatFix), gps/vel (TwistStamped, ENU), odometry/filtered (local EKF)
Output : gps_heading/imu (Imu, frame base_link, orientation = ENU yaw, 0 = east, CCW+)
"""
import math

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from robot_localization.srv import SetDatum


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class GpsHeading(Node):
    def __init__(self):
        super().__init__('gps_heading_init')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.min_speed = p('min_speed', 0.15)  # m/s, both wheels and GPS
        self.max_yaw_rate = math.radians(p('max_yaw_rate_deg', 3.0))  # deg/s: "straight"
        self.settle_time = p('settle_time', 1.0)  # s straight before samples count
        self.window_time = p('window', 1.0)  # s of samples per measurement
        self.max_spread = math.radians(p('max_window_spread_deg', 10.0))
        self.vel_sd = p('gps_vel_sd', 0.03)  # m/s: 0.4 m/s -> +/-4 deg per measurement
        self.drift_var = (math.radians(p('offset_drift_deg_per_min', 10.0)) / 60.0) ** 2  # rad^2/s
        self.max_speed_mismatch = p('max_speed_mismatch', 0.10)  # m/s: GPS vs wheel speed, else GPS is bad
        self.max_fix_sd = p('max_fix_sd', 3.0)  # m: worse fixes mean multipath, so the course is untrusted
        self.manual_heading = p('manual_heading_deg', float('nan'))  # TEST ONLY, NaN = off
        self.odom = None  # (yaw, forward speed, yaw rate)
        self.fix_sd = float('inf')  # m, from the latest fix's covariance
        self.straight_since = None
        self.samples = []  # (time, offset sample, gps speed) in the current window
        self.offset = None  # ENU heading minus odom yaw
        self.var = None  # variance of offset, rad^2
        self.var_time = None
        self.rejected = 0
        self.datum_future = None
        self.datum_set = False
        self.datum = self.create_client(SetDatum, 'datum')
        self.pub = self.create_publisher(Imu, 'gps_heading/imu', 10)
        self.create_subscription(Odometry, 'odometry/filtered', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, 'gps/fix', self.on_fix, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, 'gps/vel', self.on_vel, qos_profile_sensor_data)
        self.get_logger().info('Waiting to drive straight for a GPS heading')

    def on_odom(self, msg):
        t = msg.twist.twist
        self.odom = (yaw_of(msg.pose.pose.orientation), t.linear.x, t.angular.z)
        if self.offset is None and not math.isnan(self.manual_heading):
            self.offset = wrap(math.radians(self.manual_heading) - self.odom[0])
            self.var, self.var_time = math.radians(5.0) ** 2, seconds(msg.header.stamp)
            self.get_logger().warn(
                f'TEST ONLY: MANUAL HEADING {self.manual_heading:.1f} deg ENU (0 = east, 90 = north) assumed, '
                'not measured. Do not use for real navigation.')
        if self.offset is not None:
            self.publish(msg.header.stamp, wrap(self.odom[0] + self.offset), self.variance(seconds(msg.header.stamp)))

    def variance(self, now):
        """Offset variance now: grows with time since the last measurement."""
        return self.var + self.drift_var * max(0.0, now - self.var_time)

    def on_fix(self, msg):
        ok = msg.status.status >= NavSatStatus.STATUS_FIX and not math.isnan(msg.latitude)
        self.fix_sd = math.sqrt(max(0.0, msg.position_covariance[0])) if ok else float('inf')
        if not self.datum_set and msg.status.status >= NavSatStatus.STATUS_FIX and not math.isnan(msg.latitude):
            self.set_datum(msg)

    def on_vel(self, msg):
        if self.odom is None:
            return
        now = seconds(msg.header.stamp)
        yaw, speed, yaw_rate = self.odom
        ve, vn = msg.twist.linear.x, msg.twist.linear.y
        gps_speed = math.hypot(ve, vn)
        if (speed < self.min_speed or gps_speed < self.min_speed or abs(yaw_rate) > self.max_yaw_rate
                or abs(gps_speed - speed) > self.max_speed_mismatch or self.fix_sd > self.max_fix_sd):
            # turning, stopped, reversing, crawling, or GPS disagreeing with the wheels / poor fix: start over
            self.straight_since = None
            self.samples.clear()
            return
        if self.straight_since is None:
            self.straight_since = now
        if now - self.straight_since < self.settle_time:
            return
        self.samples.append((now, wrap(math.atan2(vn, ve) - yaw), gps_speed))
        if now - self.samples[0][0] < self.window_time:
            return
        s = sum(math.sin(x[1]) for x in self.samples) / len(self.samples)
        c = sum(math.cos(x[1]) for x in self.samples) / len(self.samples)
        mean_speed = sum(x[2] for x in self.samples) / len(self.samples)
        self.samples.clear()
        spread = math.sqrt(max(0.0, -2 * math.log(max(1e-9, math.hypot(s, c)))))  # circular sd
        if spread > self.max_spread:
            return
        self.update(math.atan2(s, c), math.atan2(self.vel_sd, mean_speed) ** 2, now)

    def update(self, z, r, now):
        log = self.get_logger()
        if self.offset is None:
            self.offset, self.var, self.var_time = z, r, now
            log.info(f'Heading initialised: odom->ENU offset {math.degrees(z):+.1f} '
                     f'+/- {math.degrees(math.sqrt(r)):.0f} deg')
            return
        p = self.variance(now)
        innovation = wrap(z - self.offset)
        if innovation ** 2 > 9 * (p + r) and self.rejected < 2:  # > 3 sigma: probably bad GPS
            self.rejected += 1
            log.warn(f'Heading measurement rejected: {math.degrees(innovation):+.1f} deg from estimate')
            return
        self.rejected = 0
        k = p / (p + r)
        self.offset = wrap(self.offset + k * innovation)
        self.var, self.var_time = (1 - k) * p, now
        log.info(f'Heading update: correction {math.degrees(k * innovation):+.1f} deg, '
                 f'offset {math.degrees(self.offset):+.1f} +/- {math.degrees(math.sqrt(self.var)):.1f} deg',
                 throttle_duration_sec=10.0)

    def set_datum(self, fix):
        """Anchor map at this fix with axes east/north (heading 0 = east)."""
        if self.datum_future is not None:
            if not self.datum_future.done():
                return
            if self.datum_future.result() is not None:
                self.datum_set = True
                self.get_logger().info(f'Map datum set at {fix.latitude:.7f}, {fix.longitude:.7f} (map = ENU)')
                return
        if not self.datum.service_is_ready():
            return
        req = SetDatum.Request()
        req.geo_pose.position.latitude = fix.latitude
        req.geo_pose.position.longitude = fix.longitude
        req.geo_pose.position.altitude = 0.0
        req.geo_pose.orientation.w = 1.0
        self.datum_future = self.datum.call_async(req)

    def publish(self, stamp, yaw, var):
        m = Imu()
        m.header.stamp = stamp
        m.header.frame_id = 'base_link'
        m.orientation.z = math.sin(yaw / 2)
        m.orientation.w = math.cos(yaw / 2)
        m.orientation_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, var]
        m.angular_velocity_covariance[0] = -1.0  # not provided
        m.linear_acceleration_covariance[0] = -1.0
        self.pub.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(GpsHeading())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass  # normal Ctrl+C / launch shutdown


if __name__ == '__main__':
    main()
