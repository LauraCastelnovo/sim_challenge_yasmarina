#!/usr/bin/env python3
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_yas_line as gy, gen_speed_profile as g
from gen_racing_line import mincurv_activeset

ap = argparse.ArgumentParser()
ap.add_argument("--track-db", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--margin", type=float, default=2.0)
A = ap.parse_args()

x, y, _, ds, s, _ = g.load_track(A.track_db)
left, right = gy.corridor(x, y, A.track_db)
lo, hi = np.minimum(left, right) + A.margin, np.maximum(left, right) - A.margin
for a,b,m in [(320,490,2.05),(490,1030,1.88),(4080,4570,1.85),(2480,2610,1.95)]: z=(s>=a)&(s<=b); lo[z]=np.minimum(left[z],right[z])+m; hi[z]=np.maximum(left[z],right[z])-m
near0 = (s < 30.0) | (s > s[-1] - 30.0)
lo[near0] = 0.0; hi[near0] = 0.0

hi[(s >= 1310) & (s <= 1365)] = np.minimum(hi[(s >= 1310) & (s <= 1365)], -1.5)
lo[(s >= 2580) & (s <= 2608)] = np.maximum(lo[(s >= 2580) & (s <= 2608)], 1.2)
hi[(s >= 2740) & (s <= 2780)] = np.minimum(hi[(s >= 2740) & (s <= 2780)], -1.0)
lo[(s >= 4235) & (s <= 4262)] = np.maximum(lo[(s >= 4235) & (s <= 4262)], 1.2)
lo[(s >= 4965) & (s <= 5022)] = np.maximum(lo[(s >= 4965) & (s <= 5022)], 1.5)

idx = np.arange(0, len(x), 10)
PX, PY, w, it, kkt = mincurv_activeset(x[idx], y[idx], lo[idx], hi[idx], lam=0.010, iters=300)
dsl = gy.closed_ds(PX, PY); sl = np.r_[0, np.cumsum(dsl)]; sq = np.arange(0, sl[-1], 0.5)
qx = np.interp(sq, sl, np.r_[PX, PX[0]]); qy = np.interp(sq, sl, np.r_[PY, PY[0]])
kern = np.ones(9) / 9.0
for _ in range(2):
    qx = np.convolve(np.r_[qx[-4:], qx, qx[:4]], kern, "valid")
    qy = np.convolve(np.r_[qy[-4:], qy, qy[:4]], kern, "valid")

with open(A.out, "w") as f:
    for row in (qx, qy, np.full(len(qx), 10.0)):
        f.write(",".join(f"{t:.6f}" for t in row) + "\n")
print("OK line06_apex2.csv")
