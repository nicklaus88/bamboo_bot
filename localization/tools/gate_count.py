#!/usr/bin/env python3
"""Count where GPS course readings are lost in gps_heading_init's gates, for a bag.
    python3 localization/tools/gate_count.py data/bags/<run> [max_yaw_rate_deg] [t_from t_to]"""
import math, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
B = sys.argv[1]; YAWR = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
T0, T1 = (float(sys.argv[3]), float(sys.argv[4])) if len(sys.argv) > 4 else (0, 1e9)
MIN_SPEED, MISMATCH, MAX_SD, SETTLE, WINDOW, SPREAD = 0.15, 0.10, 3.0, 1.0, 1.0, math.radians(10)
NS = '/a200_0305/'
yaw_of = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=B), rosbag2_py.ConverterOptions('', ''))
ty = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=[NS + 'platform/odom/filtered', NS + 'sensors/gps_0/vel', NS + 'sensors/gps_0/fix']))
odom = None; sd = math.inf; t0 = None
lost = {'slow/stopped/reversing': 0, 'turning': 0, 'speed mismatch': 0, 'poor fix': 0, 'settling (first 1 s of streak)': 0}
moving_total = 0; passed = 0; windows = 0; spread_rej = 0; meas = []; since = None; samples = []; streak_lens = []
while r.has_next():
    tp, d, t = r.read_next(); t /= 1e9; t0 = t0 or t
    m = deserialize_message(d, get_message(ty[tp])); k = tp[len(NS):]
    if k.endswith('filtered'):
        odom = (yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x, math.degrees(m.twist.twist.angular.z)); continue
    if k.endswith('fix'):
        sd = math.sqrt(max(0, m.position_covariance[0])) if m.status.status >= 0 else math.inf; continue
    if odom is None or not (T0 <= t - t0 <= T1): continue
    tw = m.twist if hasattr(m.twist, 'linear') else m.twist.twist
    g = math.hypot(tw.linear.x, tw.linear.y); yaw, v, w = odom
    reason = None
    if v < MIN_SPEED or g < MIN_SPEED: reason = 'slow/stopped/reversing'
    elif abs(w) > YAWR: reason = 'turning'
    elif abs(g - v) > MISMATCH: reason = 'speed mismatch'
    elif sd > MAX_SD: reason = 'poor fix'
    if reason != 'slow/stopped/reversing': moving_total += 1
    if reason:
        lost[reason] += 1
        if since is not None: streak_lens.append(t - since)
        since = None; samples = []; continue
    if since is None: since = t
    if t - since < SETTLE: lost['settling (first 1 s of streak)'] += 1; continue
    passed += 1; samples.append((t, wrap(math.atan2(tw.linear.y, tw.linear.x) - yaw)))
    if t - samples[0][0] < WINDOW: continue
    windows += 1
    s = sum(math.sin(x[1]) for x in samples) / len(samples); c = sum(math.cos(x[1]) for x in samples) / len(samples)
    samples = []
    if math.sqrt(max(0, -2 * math.log(max(1e-9, math.hypot(s, c))))) > SPREAD: spread_rej += 1; continue
    meas.append(t - t0)
print(f"yaw-rate limit {YAWR} deg/s, window {T0:.0f}-{min(T1, t - t0):.0f} s")
print(f"readings while driving (not slow/stopped): {moving_total}")
for k2, v2 in lost.items():
    if k2 != 'slow/stopped/reversing': print(f"  lost to {k2:32s} {v2:5d}  ({100 * v2 / max(1, moving_total):.0f}%)")
print(f"  used in a window                          {passed:5d}  ({100 * passed / max(1, moving_total):.0f}%)")
print(f"windows completed {windows}, rejected for spread {spread_rej}, heading measurements {len(meas)}")
if streak_lens: print(f"streaks of good readings: {len(streak_lens)}, median {sorted(streak_lens)[len(streak_lens)//2]:.1f} s, >=2 s: {sum(x >= 2 for x in streak_lens)}")
gaps = [b - a for a, b in zip(meas, meas[1:])]
if meas: print(f"measurement times: first {meas[0]:.0f} s; longest gap {max(gaps, default=0):.0f} s; times: {' '.join(f'{x:.0f}' for x in meas[:60])}")
