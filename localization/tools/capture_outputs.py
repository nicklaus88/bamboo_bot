"""Subscribe to localization outputs during a replay and save them to .npz on Ctrl+C/SIGINT."""
import math
import signal
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix

out = sys.argv[1]
rows = {k: [] for k in ('global', 'gps', 'local', 'heading', 'fix')}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def t(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def odom_cb(key):
    def cb(m):
        p = m.pose.pose
        rows[key].append([t(m), p.position.x, p.position.y, yaw_of(p.orientation)])
    return cb


stop = False


def request_stop(*_):
    global stop
    stop = True


rclpy.init()
n = Node('capture_outputs', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
ns = '/a200_0305'
n.create_subscription(Odometry, f'{ns}/odometry/global', odom_cb('global'), qos_profile_sensor_data)
n.create_subscription(Odometry, f'{ns}/odometry/gps', odom_cb('gps'), qos_profile_sensor_data)
n.create_subscription(Odometry, f'{ns}/platform/odom/filtered', odom_cb('local'), qos_profile_sensor_data)
n.create_subscription(Imu, f'{ns}/gps_heading/imu', lambda m: rows['heading'].append([t(m), yaw_of(m.orientation)]), 10)
n.create_subscription(NavSatFix, f'{ns}/sensors/gps_0/fix',
                      lambda m: rows['fix'].append([t(m), m.latitude, m.longitude]), qos_profile_sensor_data)
signal.signal(signal.SIGINT, request_stop)
signal.signal(signal.SIGTERM, request_stop)
while not stop:  # spin in short steps so a signal is noticed even when no messages arrive
    rclpy.spin_once(n, timeout_sec=0.2)
np.savez(out, **{k: np.array(v, dtype=float) for k, v in rows.items()})
print({k: len(v) for k, v in rows.items()}, flush=True)
