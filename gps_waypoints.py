#!/usr/bin/env python3
"""GPS waypoints for the Husky: record them, make test ones, send them to Nav2.

Run ON THE ROBOT (its clock stamps the messages), after `source /etc/clearpath/setup.bash`:

  gps_waypoints.py record FILE [--name NAME] [--seconds 10]
      Average the GPS fix while parked and append it to FILE (YAML).
  gps_waypoints.py synth FILE E,N [E,N ...] [--seconds 5]
      Write waypoints at east/north offsets in metres from the current averaged fix
      (indoor and pipeline tests), e.g.  synth test.yaml 3,0 3,3 0,3
  gps_waypoints.py send FILE [--loops 0]
      Send FILE to Nav2's waypoint_follower (FollowGPSWaypoints). Ctrl+C cancels.

Each sent waypoint faces along the leg that arrives at it (the first faces the second),
so the robot does not turn on the spot at every waypoint.
FILE format:  waypoints: [{name: wp1, lat: 29.6440731, lon: -82.3458105}, ...]
"""
import argparse
import math
import signal
import sys
import time

import rclpy
import yaml
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geographic_msgs.msg import GeoPose
from nav2_msgs.action import FollowGPSWaypoints
from sensor_msgs.msg import NavSatFix, NavSatStatus

NS = '/a200_0305'
M_PER_DEG_LAT = 110574.0


def m_per_deg_lon(lat):
    return 111320.0 * math.cos(math.radians(lat))


def average_fix(node, seconds):
    fixes = []
    node.create_subscription(
        NavSatFix, f'{NS}/sensors/gps_0/fix',
        lambda m: fixes.append(m) if m.status.status >= NavSatStatus.STATUS_FIX and not math.isnan(m.latitude) else None,
        qos_profile_sensor_data)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not fixes:
        sys.exit('No GPS fix received (is the GPS driver running, and is there a fix?)')
    lat = sum(f.latitude for f in fixes) / len(fixes)
    lon = sum(f.longitude for f in fixes) / len(fixes)
    sd = math.sqrt(sorted(f.position_covariance[0] for f in fixes)[len(fixes) // 2])
    print(f'Averaged {len(fixes)} fixes: {lat:.7f}, {lon:.7f} (receiver sd ~{sd:.1f} m)')
    return lat, lon


def load(path):
    try:
        with open(path) as f:
            return (yaml.safe_load(f) or {}).get('waypoints', [])
    except FileNotFoundError:
        return []


def save(path, waypoints):
    with open(path, 'w') as f:
        yaml.safe_dump({'waypoints': waypoints}, f, default_flow_style=None, sort_keys=False)
    print(f'{path}: {len(waypoints)} waypoints')


def bearing(a, b):
    """ENU yaw (0 = east, CCW+) from waypoint a to b."""
    de = (b['lon'] - a['lon']) * m_per_deg_lon(a['lat'])
    dn = (b['lat'] - a['lat']) * M_PER_DEG_LAT
    return math.atan2(dn, de)


def send(node, waypoints, loops):
    if not waypoints:
        sys.exit('No waypoints to send')
    poses = []
    for i, w in enumerate(waypoints):
        p = GeoPose()
        p.position.latitude, p.position.longitude = float(w['lat']), float(w['lon'])
        if len(waypoints) > 1:
            yaw = bearing(waypoints[i - 1], w) if i else bearing(w, waypoints[1])
            p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        poses.append(p)
    client = ActionClient(node, FollowGPSWaypoints, f'{NS}/follow_gps_waypoints')
    if not client.wait_for_server(timeout_sec=10.0):
        sys.exit(f'Action server {NS}/follow_gps_waypoints not available (is Nav2 running?)')
    goal = FollowGPSWaypoints.Goal(gps_poses=poses, number_of_loops=loops)

    def feedback(msg):
        node.get_logger().info(f'Heading for waypoint {msg.feedback.current_waypoint + 1}/{len(poses)}',
                               throttle_duration_sec=5.0)

    future = client.send_goal_async(goal, feedback_callback=feedback)
    rclpy.spin_until_future_complete(node, future)
    handle = future.result()
    if not handle.accepted:
        sys.exit('Goal rejected by waypoint_follower')
    print(f'Goal accepted: {len(poses)} waypoints. Ctrl+C cancels.')
    cancelled = []
    signal.signal(signal.SIGINT, lambda *_: cancelled.append(True))
    signal.signal(signal.SIGTERM, lambda *_: cancelled.append(True))
    result = handle.get_result_async()
    while not result.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        if cancelled:
            print('Cancelling...')
            c = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, c, timeout_sec=5.0)
            cancelled.clear()
    r = result.result()
    status = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(r.status, str(r.status))
    print(f'Result: {status}, error_code {r.result.error_code}')
    for m in r.result.missed_waypoints:
        print(f'  missed waypoint {m.index + 1}: map ({m.goal.pose.position.x:.2f}, {m.goal.pose.position.y:.2f})'
              f' error {m.error_code}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record')
    r.add_argument('file')
    r.add_argument('--name')
    r.add_argument('--seconds', type=float, default=10.0)
    s = sub.add_parser('synth')
    s.add_argument('file')
    s.add_argument('offsets', nargs='+', help='E,N offsets in metres')
    s.add_argument('--seconds', type=float, default=5.0)
    d = sub.add_parser('send')
    d.add_argument('file')
    d.add_argument('--loops', type=int, default=0)
    a = ap.parse_args()

    rclpy.init()
    node = Node('gps_waypoints')
    try:
        if a.cmd == 'record':
            lat, lon = average_fix(node, a.seconds)
            wps = load(a.file)
            wps.append({'name': a.name or f'wp{len(wps) + 1}', 'lat': round(lat, 8), 'lon': round(lon, 8)})
            save(a.file, wps)
        elif a.cmd == 'synth':
            lat, lon = average_fix(node, a.seconds)
            wps = []
            for i, off in enumerate(a.offsets):
                e, n = (float(v) for v in off.split(','))
                wps.append({'name': f'test{i + 1}', 'lat': round(lat + n / M_PER_DEG_LAT, 8),
                            'lon': round(lon + e / m_per_deg_lon(lat), 8)})
            save(a.file, wps)
        else:
            send(node, load(a.file), a.loops)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
