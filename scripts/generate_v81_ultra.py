#!/usr/bin/env python3
import os, numpy as np
BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(BASE_DIR, "reference", "v65_v64_c8.csv")
DST = os.path.join(BASE_DIR, "reference", "v81_ultra.csv")
x, y, v = [np.array([float(t) for t in l.split(",") if t.strip()]) for l in open(SRC) if l.strip()]
ds = np.hypot(np.diff(np.r_[x, x[0]]), np.diff(np.r_[y, y[0]]))
s = np.r_[0.0, np.cumsum(ds)[:-1]]
w = lambda a, b, r=40.0: np.clip(np.minimum((s - a) / r, (b - s) / r), 0.0, 1.0)
safe_zone = np.maximum.reduce([w(1120, 1520, 45.0), w(2050, 2780, 50.0), w(3150, 3680, 45.0), w(4020, 4620, 45.0)])
boost = 0.042 * (1.0 - safe_zone) + 0.032 * w(780, 1150, 40.0)
vn = np.minimum(v * (1.0 + boost), 81.6)
for _ in range(3):
    for i in range(len(vn) - 1, 0, -1):
        vn[i - 1] = min(vn[i - 1], np.sqrt(vn[i] ** 2 + 2.0 * 16.0 * ds[i - 1]))
tx, ty = np.roll(x, -1) - np.roll(x, 1), np.roll(y, -1) - np.roll(y, 1)
L = np.hypot(tx, ty)
nx, ny = -ty / L, tx / L
k = (tx * (np.roll(y, -1) - 2 * y + np.roll(y, 1)) - ty * (np.roll(x, -1) - 2 * x + np.roll(x, 1))) / (L ** 3)
apex_zone = w(780, 1120, 45.0) + w(3650, 3980, 45.0)
shift = 0.25 * apex_zone * np.sign(k)
with open(DST, "w") as f:
    for row in (x + shift * nx, y + shift * ny, vn):
        f.write(",".join(f"{val:.6f}" for val in row) + "\n")
print(f"Generated {DST} (L={ds.sum():.1f} m, t_est={np.sum(ds/vn):.2f} s)")
