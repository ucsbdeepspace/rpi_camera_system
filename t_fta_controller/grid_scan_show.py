#!/usr/bin/env python3
"""Firmware grid_scan on T -> results/pd_grid_scan_<stamp>.npz/.png (heatmap). Amp off after.

    python3 t_fta_controller/grid_scan_show.py [x1,y1,x2,y2] [step]
"""
import sys, time, os, numpy as np, serial
sys.path.insert(0, '/home/pi/fta_camera_timing/t_fta_controller'); sys.path.insert(0, '/home/pi/fta_camera_timing/rx_pmw')
from acquire_track import TLink, T_PORT, BAUD, grid_scan, ramp
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
win = [int(v) for v in (sys.argv[1] if len(sys.argv) > 1 else "1515,2030,1835,2350").split(",")]
step = int(sys.argv[2]) if len(sys.argv) > 2 else 15
ts = serial.Serial(T_PORT, BAUD, timeout=0.002); time.sleep(0.3); ts.reset_input_buffer(); t = TLink(ts)
try:
    st = t.status(); print("T", st)
    if st is None or st[3]: raise SystemExit("T not idle")
    sc = grid_scan(t, win, step, print)
finally:
    t.estop(); t.cmd("stop", 0.1); t.cmd("set_roi 95 95 4000 4000", 0.05)
    st = t.status()
    if st: ramp(t, st[1], st[2], 2048, 2048)
    t.cmd("amp_disable", 0.1); print("cleanup T", t.status())
v, x, y = sc[:, 0], sc[:, 1], sc[:, 2]
i = v.argmax(); print("n %d  max %.0f at (%d,%d)  min %.0f  median %.0f" % (len(v), v.max(), x[i], y[i], v.min(), np.median(v)))
stamp = time.strftime("%Y%m%dT%H%M%S")
out = "/home/pi/fta_camera_timing/results/pd_grid_scan_%s" % stamp
np.savez(out + ".npz", scan=sc, scan_cols=["pd", "x", "y"], window=win, step=step)
xs, ys = np.unique(x), np.unique(y); Z = np.full((len(ys), len(xs)), np.nan)
for vv, xx, yy in sc: Z[np.searchsorted(ys, yy), np.searchsorted(xs, xx)] = vv
fig, ax = plt.subplots(figsize=(6.4, 5.6))
im = ax.imshow(Z, origin="lower", extent=[xs[0]-step/2, xs[-1]+step/2, ys[0]-step/2, ys[-1]+step/2], cmap="viridis")
ax.plot(x[i], y[i], "+", color="white", ms=12, mew=1.5)
ax.set_xlabel("T x (DAC counts)"); ax.set_ylabel("T y (DAC counts)")
ax.set_title("Photodiode grid scan %s  -- peak %.0f at (%d, %d)" % (stamp, v.max(), x[i], y[i]), fontsize=10)
fig.colorbar(im, ax=ax, label="PD (ADC counts)"); fig.tight_layout(); fig.savefig(out + ".png", dpi=120)
print("saved", out + ".png")
