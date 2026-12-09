#!/usr/bin/env python3
"""Model check of a gain set on the RX plant: stability, Ms, closed-loop |T|/lag 1-25 Hz.

    python3 rx_pmw/check_gains.py y 1773 328724 33 405 117.3 1.61
    python3 rx_pmw/check_gains.py x 1876 183032 17 405 13.6 0.89 [--prefix open_bode_new_]
"""
import argparse, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pmw_plant as M  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("axis", choices="xy")
for k in ("kp", "ki", "kd", "fc", "notch_hz", "notch_q"):
    ap.add_argument(k, type=float)
ap.add_argument("--prefix", default="open_bode_r00_")
a = ap.parse_args()
Tr, r = M.evaluate(M.load(a.axis, a.prefix), a.kp, a.ki, a.kd, a.fc, (a.notch_hz, a.notch_q))
m = np.abs(Tr)
print("stable %s  Ms %.2f  Tpeak %.2f @ %.0f Hz  f90 %.1f Hz" % (r["stable"], r["ms"], m.max(), M.FQ[m.argmax()], r["f90"]))
print("  ".join("%g Hz %.2f/%.0f deg" % (f, abs(M.at(Tr, f)), np.degrees(np.angle(M.at(Tr, f)))) for f in (1, 5, 10, 15, 20, 25)))
