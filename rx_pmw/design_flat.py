#!/usr/bin/env python3
"""Random local search for gains giving flat closed-loop |T| over 1-20 Hz on the RX plant.

Cost = max | |T|-1 | over 1-20 Hz + soft penalties (Ms > 1.7, Tpeak > 1.35); unstable
rejected. Tunes kp, ki, kd, notch Hz/Q and fc. --notch-range bounds the notch (Y used
105-130 to sit on its 117 Hz mode; X 10-30). Starts from --seed kp,ki,kd,nhz,nq,fc.
Note fc (set_fc) is SHARED by both loops in firmware: recheck the other axis with
check_gains.py at the chosen fc.

    python3 rx_pmw/design_flat.py y --seed 2402,123580,19,117,2,900 --notch-range 105,130
"""
import argparse, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pmw_plant as M  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("axis", choices="xy")
ap.add_argument("--seed", required=True)
ap.add_argument("--notch-range", default="10,30")
ap.add_argument("--iters", type=int, default=5000)
ap.add_argument("--prefix", default="open_bode_r00_")
a = ap.parse_args()
P = M.load(a.axis, a.prefix)
band = (M.FQ >= 1) & (M.FQ <= 20)
nlo, nhi = (float(v) for v in a.notch_range.split(","))


def cost(v):
    Tr, r = M.evaluate(P, v[0], v[1], v[2], v[5], (v[3], v[4]))
    if not r["stable"]:
        return 1e9
    m = np.abs(Tr)
    return np.max(np.abs(m[band] - 1)) + 10 * max(0, r["ms"] - 1.7) + 10 * max(0, m.max() - 1.35)


rng = np.random.default_rng(1)
cur = [float(x) for x in a.seed.split(",")]
cs = cost(cur)
for it in range(a.iters):
    t = 1.0 if it < a.iters // 2 else 0.3
    v = [cur[0] * np.exp(rng.normal(0, .15 * t)), cur[1] * np.exp(rng.normal(0, .25 * t)),
         max(0, cur[2] * np.exp(rng.normal(0, .3 * t)) + rng.normal(0, 3 * t)),
         float(np.clip(cur[3] + rng.normal(0, 1.5 * t), nlo, nhi)),
         float(np.clip(cur[4] * np.exp(rng.normal(0, .25 * t)), .2, 8)),
         float(np.clip(cur[5] * np.exp(rng.normal(0, .3 * t)), 40, 1500))]
    c = cost(v)
    if c < cs:
        cur, cs = v, c
Tr, r = M.evaluate(P, cur[0], cur[1], cur[2], cur[5], (cur[3], cur[4]))
print("kp %.0f ki %.0f kd %.1f notch %.1f:%.2f fc %.0f | cost %.3f Ms %.2f f90 %.1f"
      % (cur[0], cur[1], cur[2], cur[3], cur[4], cur[5], cs, r["ms"], r["f90"]))
print("  ".join("%g Hz %.2f/%.0f deg" % (f, abs(M.at(Tr, f)), np.degrees(np.angle(M.at(Tr, f)))) for f in (1, 5, 10, 15, 20, 25)))
