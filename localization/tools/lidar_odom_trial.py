#!/usr/bin/env python3
"""Rough trial: does lidar scan matching (KISS-ICP on the 2D scan) drift less in heading than the
robot's own odometry (wheels + gyro)? Reference: GPS Doppler course on good straight stretches.
    <venv>/bin/python localization/tools/lidar_odom_trial.py data/bags/<run>"""
import math, sys, time
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from kiss_icp.kiss_icp import KissICP
from kiss_icp.config import KISSConfig

B = sys.argv[1]; NS = '/a200_0305/'
yaw_of = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
wrapd = lambda a: (a + 180) % 360 - 180
cfg = KISSConfig(); cfg.data.max_range = 30.0; cfg.data.min_range = 0.9; cfg.data.deskew = False
cfg.mapping.voxel_size = 0.25
icp = KissICP(cfg)
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=B), rosbag2_py.ConverterOptions('', ''))
ty = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=[NS + x for x in ('sensors/lidar3d_0/scan', 'platform/odom/filtered', 'sensors/gps_0/vel', 'sensors/gps_0/fix')]))
L = []; O = []; ref = []; odom = None; sd = math.inf; t0 = None; cpu = 0.0; n = 0
while r.has_next():
    tp, d, t = r.read_next(); t /= 1e9; t0 = t0 or t
    m = deserialize_message(d, get_message(ty[tp])); k = tp[len(NS):]
    if k.endswith('scan'):
        a = m.angle_min + m.angle_increment * np.arange(len(m.ranges)); rg = np.asarray(m.ranges)
        ok = np.isfinite(rg) & (rg > m.range_min) & (rg < m.range_max)
        pts = np.c_[rg[ok] * np.cos(a[ok]), rg[ok] * np.sin(a[ok]), np.zeros(ok.sum())]
        if len(pts) < 50: continue
        c0 = time.process_time(); icp.register_frame(pts, np.zeros(len(pts))); cpu += time.process_time() - c0; n += 1
        P = icp.last_pose; L.append((t, math.degrees(math.atan2(P[1, 0], P[0, 0]))))
    elif k.endswith('filtered'):
        odom = (math.degrees(yaw_of(m.pose.pose.orientation)), m.twist.twist.linear.x, math.degrees(m.twist.twist.angular.z)); O.append((t, odom[0]))
    elif k.endswith('fix'):
        sd = math.sqrt(max(0, m.position_covariance[0])) if m.status.status >= 0 else math.inf
    elif odom:
        tw = m.twist if hasattr(m.twist, 'linear') else m.twist.twist; g = math.hypot(tw.linear.x, tw.linear.y)
        if odom[1] > 0.3 and abs(g - odom[1]) < 0.1 and abs(odom[2]) < 3 and sd <= 3:
            ref.append((t, math.degrees(math.atan2(tw.linear.y, tw.linear.x))))
L = np.array(L); O = np.array(O); ref = np.array(ref)
print(f"scans matched {n}, CPU {1000 * cpu / n:.1f} ms/scan on this laptop ({100 * cpu / (L[-1, 0] - L[0, 0]):.0f}% of one core at the recorded rate)")
# unwrap yaw tracks, sample at reference times; offset = GPS course - yaw (constant if no drift)
def offsets(track):
    y = np.degrees(np.unwrap(np.radians(track[:, 1])))
    return np.array([wrapd(c - np.interp(t, track[:, 0], y)) for t, c in ref])
oo, ol = offsets(O), offsets(L)
oo -= np.median(oo[:20]); ol -= np.median(ol[:20])  # zero both at the first straight stretch
oo = (oo + 180) % 360 - 180; ol = (ol + 180) % 360 - 180
tt = ref[:, 0] - t0
print(f"reference samples (good straight GPS course): {len(ref)}")
print(" time bin   odom heading drift   lidar heading drift   (deg, median per bin, relative to first stretch)")
for b in range(0, int(tt.max()) + 60, 60):
    s = (tt >= b) & (tt < b + 60)
    if s.sum() >= 5: print(f" {b:4d}-{b + 60:4d}s   {np.median(oo[s]):+7.1f}             {np.median(ol[s]):+7.1f}      (n={s.sum()})")
# total turning, for scale
yo = np.degrees(np.unwrap(np.radians(O[:, 1]))); print(f"total turning (odom): {np.sum(np.abs(np.diff(yo))):.0f} deg")
