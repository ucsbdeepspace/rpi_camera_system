#!/usr/bin/env python3
"""Photodiode meter with TX parked on the coupling peak (amp on, no dither), for setting
the attenuator: big live reading, red above 3500 (PA0 has no clamp: keep it < 4095 = 3.3 V),
green near --target. q quits; cleanup: !, stream stop, ramp to 2048, amp off.

    python3 t_fta_controller/pd_peak_meter.py X Y [--target 1000] [--secs 900]
"""
import argparse, os, signal, sys, time
import numpy as np, serial, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from acquire_track import TLink, T_PORT, BAUD, ramp  # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("x", type=int); ap.add_argument("y", type=int)
ap.add_argument("--target", type=float, default=1000); ap.add_argument("--secs", type=float, default=900)
a = ap.parse_args(); os.environ.setdefault("DISPLAY", ":0")
ts = serial.Serial(T_PORT, BAUD, timeout=0.01); time.sleep(0.3); ts.reset_input_buffer(); t = TLink(ts)
stop = {"now": False}
signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True)); signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))
try:
    st = t.status()
    if st is None or st[3]: raise SystemExit("T not idle")
    t.cmd("set_x 2048"); t.cmd("set_y 2048"); t.cmd("amp_enable", 0.1)
    ramp(t, 2048, 2048, a.x, a.y, step=10); time.sleep(0.3)
    t.cmd("adc_stream_start 1", 0.05)
    W = "PD at the peak (q quits)"; cv2.namedWindow(W, cv2.WINDOW_AUTOSIZE)
    hist, t_end, last = [], time.time() + a.secs, 0
    while time.time() < t_end and not stop["now"]:
        for ln in t.lines(0.03):
            if ln.startswith("a "):
                try: hist.append(int(ln[2:]))
                except ValueError: pass
        hist = hist[-3000:]
        if hist and time.time() - last > 0.05:
            last = time.time(); cur = np.mean(hist[-100:]); mx = max(hist[-500:])
            col = (0, 0, 255) if mx >= 3500 else ((0, 255, 0) if abs(cur - a.target) < 0.2 * a.target else (0, 220, 255))
            img = np.zeros((300, 720, 3), np.uint8)
            cv2.putText(img, "%6.0f" % cur, (20, 140), cv2.FONT_HERSHEY_SIMPLEX, 4.2, col, 9)
            msg = "TOO HIGH - turn it down!" if mx >= 3500 else ("good" if col == (0, 255, 0) else
                  ("turn it up" if cur < a.target else "turn it down a bit"))
            cv2.putText(img, msg, (20, 200), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 2)
            cv2.putText(img, "target %.0f   max %d   (4095 = 3.3 V, clipped)" % (a.target, mx), (20, 240),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (220, 220, 220), 2)
            cv2.putText(img, "TX parked at (%d, %d), amp on, no dither" % (a.x, a.y), (20, 280),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (160, 160, 160), 1)
            cv2.imshow(W, img)
            if (cv2.waitKey(1) & 0xFF) == ord('q') or cv2.getWindowProperty(W, cv2.WND_PROP_VISIBLE) < 1: break
finally:
    t.estop(); t.cmd("adc_stream_stop", 0.1); t.cmd("stop", 0.1); t.drain(0.2); t.cmd("set_roi 95 95 4000 4000", 0.05)
    st = t.status()
    if st: ramp(t, st[1], st[2], 2048, 2048, step=10)
    t.cmd("amp_disable", 0.1); print("cleanup T", t.status(), flush=True)
