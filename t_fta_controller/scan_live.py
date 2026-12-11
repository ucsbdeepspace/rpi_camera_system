#!/usr/bin/env python3
"""Repeating coarse T grid scan with an on-screen map: for re-centring the coupling spot
by moving a mount while watching. Each pass: firmware grid_scan over --window at --step
(amp on only during the scan), full ROI restored, map drawn with the peak and the DAC
centre (2048, 2048) marked. q in the window (or SIGTERM) stops; cleanup ramps to 2048,
amp off.

    python3 t_fta_controller/scan_live.py [--window 95,95,4000,4000] [--step 100] [--secs 1800]
"""
import argparse, os, signal, sys, time
import numpy as np, serial, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from acquire_track import TLink, T_PORT, BAUD, grid_scan, ramp  # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument("--window", default="95,95,4000,4000")
ap.add_argument("--step", type=int, default=100); ap.add_argument("--secs", type=float, default=1800)
a = ap.parse_args(); win = [int(v) for v in a.window.split(",")]
os.environ.setdefault("DISPLAY", ":0")
ts = serial.Serial(T_PORT, BAUD, timeout=0.002); time.sleep(0.3); ts.reset_input_buffer(); t = TLink(ts)
stop = {"now": False}
signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True)); signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))
W = "T scan live (q quits)"; cv2.namedWindow(W, cv2.WINDOW_AUTOSIZE)
t_end, n = time.time() + a.secs, 0
try:
    st = t.status()
    if st is None or st[3]: raise SystemExit("T not idle")
    while time.time() < t_end and not stop["now"]:
        sc = grid_scan(t, win, a.step, lambda m: None); n += 1
        t.cmd("amp_disable", 0.05)
        v, x, y = sc[:, 0], sc[:, 1], sc[:, 2]
        xs, ys = np.unique(x), np.unique(y); Z = np.zeros((len(ys), len(xs)))
        for vv, xx, yy in sc: Z[np.searchsorted(ys, yy), np.searchsorted(xs, xx)] = vv
        S = 600 // max(len(xs), len(ys))
        img = cv2.applyColorMap(np.clip(Z[::-1] / max(300, v.max()) * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_VIRIDIS)
        img = cv2.resize(img, (len(xs) * S, len(ys) * S), interpolation=cv2.INTER_NEAREST)
        def px(X, Y): return (int((X - xs[0]) / a.step * S + S / 2), int((ys[-1] - Y) / a.step * S + S / 2))
        cv2.drawMarker(img, px(2048, 2048), (255, 255, 255), cv2.MARKER_CROSS, 30, 1)
        i = np.argmax(v); lit = v.max() > 80
        if lit: cv2.drawMarker(img, px(x[i], y[i]), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 24, 2)
        pad = np.zeros((90, img.shape[1], 3), np.uint8)
        txt1 = ("peak %4.0f at x %d, y %d" % (v.max(), x[i], y[i])) if lit else "no beam in range (max %.0f)" % v.max()
        txt2 = ("move it by dx %+d, dy %+d to centre" % (2048 - x[i], 2048 - y[i])) if lit else "keep sweeping the mount slowly"
        cv2.putText(pad, txt1, (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.putText(pad, txt2 + "   scan %d" % n, (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
        cv2.imshow(W, np.vstack([pad, img])); print(time.strftime("%H:%M:%S"), txt1, flush=True)
        if (cv2.waitKey(50) & 0xFF) == ord('q') or cv2.getWindowProperty(W, cv2.WND_PROP_VISIBLE) < 1: break
finally:
    t.estop(); t.cmd("stop", 0.1); t.cmd("set_roi 95 95 4000 4000", 0.05)
    st = t.status()
    if st: ramp(t, st[1], st[2], 2048, 2048)
    t.cmd("amp_disable", 0.1); print("cleanup T", t.status(), flush=True)
