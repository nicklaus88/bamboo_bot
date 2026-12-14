#!/usr/bin/env python3
"""Review a drive bag: Doppler course vs odom yaw, wheel speed, GPS quality, global vs GPS position."""
import math, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

NS = '/a200_0305/'
TOPICS = ['platform/odom/filtered', 'sensors/gps_0/vel', 'sensors/gps_0/fix', 'odometry/global',
          'odometry/gps', 'gps_heading/imu', 'platform/cmd_vel', 'joy_teleop/cmd_vel', 'sensors/imu_0/data']
yaw_of = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
wrapd = lambda a: (a + 180) % 360 - 180

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1]), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=[NS + t for t in TOPICS if NS + t in types]))
odom = None; t0 = None; last = {}; rows = []; nxt = 0
while r.has_next():
    tp, data, t = r.read_next(); t /= 1e9
    t0 = t0 or t
    m = deserialize_message(data, get_message(types[tp])); k = tp[len(NS):]
    if k == 'platform/odom/filtered':
        odom = (math.degrees(yaw_of(m.pose.pose.orientation)), m.twist.twist.linear.x, math.degrees(m.twist.twist.angular.z))
    elif k == 'sensors/gps_0/vel' and odom:
        tw = m.twist if hasattr(m.twist, 'linear') else m.twist.twist
        ve, vn = tw.linear.x, tw.linear.y
        last['dop'] = (math.hypot(ve, vn), math.degrees(math.atan2(vn, ve)))
    elif k == 'sensors/gps_0/fix':
        last['fix'] = (m.status.status, math.sqrt(max(0, m.position_covariance[0])))
    elif k in ('odometry/global', 'odometry/gps'):
        last[k] = (m.pose.pose.position.x, m.pose.pose.position.y, math.degrees(yaw_of(m.pose.pose.orientation)))
    elif k == 'gps_heading/imu':
        last['hd'] = math.degrees(yaw_of(m.orientation))
    elif k.endswith('cmd_vel'):
        tw = m.twist if hasattr(m, 'twist') else m
        last[k] = (tw.linear.x, tw.angular.z)
    if t - t0 >= nxt and odom and 'dop' in last and 'odometry/global' in last and 'odometry/gps' in last:
        nxt += float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
        sp, crs = last['dop']; g = last['odometry/global']; p = last['odometry/gps']
        off = wrapd(crs - odom[0]) if sp > 0.15 and odom[1] > 0.15 else float('nan')
        nav = last.get('platform/cmd_vel', (0, 0)); joy = last.get('joy_teleop/cmd_vel', (0, 0))
        print(f"{t - t0:6.1f} wheel v{odom[1]:+.2f} w{odom[2]:+5.1f} odomyaw{odom[0]:+6.0f} | dop {sp:.2f}@{crs:+5.0f} off{off:+6.0f} | "
              f"fix st{last['fix'][0]} sd{last['fix'][1]:4.1f} | gps({p[0]:6.1f},{p[1]:6.1f}) glob({g[0]:6.1f},{g[1]:6.1f}) yaw{g[2]:+5.0f} "
              f"hd{last.get('hd', float('nan')):+5.0f} | nav {nav[0]:+.2f},{nav[1]:+.2f} joy {joy[0]:+.2f}")
