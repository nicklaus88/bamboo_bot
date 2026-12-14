"""Score a replay: global EKF heading and position against GPS.
    python3 localization/tools/heading_check.py data/replay/<run>_outputs.npz

Heading check, independent of the Doppler course the heading node uses: over 15 s stretches
where GPS positions moved >= 4 m, compare the GPS displacement direction with the local
odometry displacement rotated into map by (global yaw - local yaw). Map is east/north."""
import math
import sys

import numpy as np

A = np.load(sys.argv[1])
g, p, h, l, f = A['global'], A['gps'], A['heading'], A['local'], A['fix']
t0 = f[0, 0]
if not len(h):
    sys.exit('heading never published')
print(f"heading published from t={h[0, 0] - t0:.1f}s")
E = (f[:, 2] - f[0, 2]) * 111320 * math.cos(math.radians(f[0, 1]))
N = (f[:, 1] - f[0, 1]) * 110574
yl = np.unwrap(l[:, 3])
off = np.interp(l[:, 0], g[:, 0], np.unwrap(g[:, 3])) - yl  # map yaw - odom yaw
dx, dy = np.diff(l[:, 1]), np.diff(l[:, 2])
c, s = np.cos(off[1:]), np.sin(off[1:])
me, mn = np.concatenate([[0], np.cumsum(c * dx - s * dy)]), np.concatenate([[0], np.cumsum(s * dx + c * dy)])
rows = []
for ta in np.arange(h[0, 0], f[-1, 0] - 15, 2.0):
    tb = ta + 15
    ge = np.interp(tb, f[:, 0], E) - np.interp(ta, f[:, 0], E)
    gn = np.interp(tb, f[:, 0], N) - np.interp(ta, f[:, 0], N)
    if math.hypot(ge, gn) < 4:
        continue
    oe = np.interp(tb, l[:, 0], me) - np.interp(ta, l[:, 0], me)
    on = np.interp(tb, l[:, 0], mn) - np.interp(ta, l[:, 0], mn)
    d = math.atan2(gn, ge) - math.atan2(on, oe)
    rows.append((ta - t0, math.degrees(math.atan2(math.sin(d), math.cos(d)))))
if rows:
    o = np.array(rows)
    print(f"heading error (GPS displacement - odometry in map), {len(o)} stretches: median {np.median(o[:, 1]):+.1f}, "
          f"mean |err| {np.abs(o[:, 1]).mean():.1f}, worst {o[np.abs(o[:, 1]).argmax(), 1]:+.1f} deg")
    for lo in range(0, int(o[-1, 0]) + 1, 30):
        sel = (o[:, 0] >= lo) & (o[:, 0] < lo + 30)
        if sel.sum():
            print(f"  t {lo:3d}-{lo + 30:3d}s: median {np.median(o[sel, 1]):+6.1f}  (n={sel.sum()})")
gx, gy = np.interp(p[:, 0], g[:, 0], g[:, 1]), np.interp(p[:, 0], g[:, 0], g[:, 2])
err = np.hypot(gx - p[:, 1], gy - p[:, 2])
print(f"global position vs GPS in map: median {np.median(err):.2f} m, 95% {np.percentile(err, 95):.2f} m, max {err.max():.2f} m")
print(f"odometry/gps messages > 200 m from origin: {(np.hypot(p[:, 1], p[:, 2]) > 200).sum()}")
