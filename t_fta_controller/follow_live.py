#!/usr/bin/env python3
"""Live coupling-position display for steering a mount: TX locks onto the spot with the
dither lock-in and follows it while the mount is moved; the window shows the lock position
(20/s, with a trail), the target box and the power. If the lock loses the spot (power below
bg + 25 % of the locked level for 0.5 s) it stops, parks at 2048 with the amp off, does a
fast coarse scan (step 200, a few s) and re-locks. q in the window (or SIGTERM) quits;
cleanup: !, stop, full ROI, ramp to 2048, amp off.

    python3 t_fta_controller/follow_live.py [--target 2350,2300] [--box 150] [--secs 1800]
"""
import argparse, os, signal, sys, time
import numpy as np, serial, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from acquire_track import TLink, T_PORT, BAUD, grid_scan, ramp  # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument("--target", default="2350,2300")
ap.add_argument("--box", type=int, default=150); ap.add_argument("--secs", type=float, default=1800)
ap.add_argument("--fd", type=float, default=200); ap.add_argument("--a", type=int, default=60)
ap.add_argument("--n", type=int, default=8); ap.add_argument("--phi", type=float, default=175)
ap.add_argument("--kp-x", type=float, default=0.75); ap.add_argument("--kp-y", type=float, default=1.07)
a = ap.parse_args(); TX, TY = (int(v) for v in a.target.split(","))
os.environ.setdefault("DISPLAY", ":0")
ts = serial.Serial(T_PORT, BAUD, timeout=0.002); time.sleep(0.3); ts.reset_input_buffer(); t = TLink(ts)
stop = {"now": False}
signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True)); signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))
W = "TX follow (q quits)"; cv2.namedWindow(W, cv2.WINDOW_AUTOSIZE); cv2.moveWindow(W, 1250, 40)
S = 520 / 4096.0
def P(x, y): return (int(x * S), int((4096 - y) * S))
def draw(trail, power, msg, col=(255, 255, 255)):
    img = np.full((520, 520, 3), 30, np.uint8)
    for v in range(0, 4097, 512):
        cv2.line(img, P(v, 0), P(v, 4096), (55, 55, 55), 1); cv2.line(img, P(0, v), P(4096, v), (55, 55, 55), 1)
    cv2.rectangle(img, P(95, 95), P(1100, 4000), (40, 40, 90), -1)               # erratic x region
    cv2.drawMarker(img, P(2048, 2048), (200, 200, 200), cv2.MARKER_CROSS, 30, 1)
    cv2.rectangle(img, P(TX - a.box, TY - a.box), P(TX + a.box, TY + a.box), (0, 255, 255), 2)
    for i in range(1, len(trail)):
        cv2.line(img, P(*trail[i - 1]), P(*trail[i]), (0, 120, 255), 1)
    if trail: cv2.drawMarker(img, P(*trail[-1]), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 26, 3)
    pad = np.zeros((100, 520, 3), np.uint8)
    cv2.putText(pad, msg, (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.75, col, 2)
    if trail:
        dx, dy = TX - trail[-1][0], TY - trail[-1][1]
        ok = abs(dx) <= a.box and abs(dy) <= a.box
        cv2.putText(pad, "at %d, %d   to go: x %+d, y %+d" % (trail[-1][0], trail[-1][1], dx, dy), (10, 62),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0) if ok else (255, 255, 255), 2)
    cv2.putText(pad, "power %.0f" % power, (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
    cv2.imshow(W, np.vstack([pad, img]))
    k = cv2.waitKey(1) & 0xFF
    return k == ord('q') or cv2.getWindowProperty(W, cv2.WND_PROP_VISIBLE) < 1
def park():
    t.estop(); t.cmd("stop", 0.1); t.cmd("set_roi 95 95 4000 4000", 0.05)
    st = t.status()
    if st: ramp(t, st[1], st[2], 2048, 2048)
    t.cmd("amp_disable", 0.1)
t_end, trail, quit_ = time.time() + a.secs, [], False
try:
    st = t.status()
    if st is None or st[3]: raise SystemExit("T not idle")
    while time.time() < t_end and not stop["now"] and not quit_:
        quit_ = draw(trail, 0, "scanning for the spot...", (0, 200, 255))
        sc = grid_scan(t, [95, 95, 4000, 4000], 200, lambda m: None); t.cmd("amp_disable", 0.05)
        v, x, y = sc[:, 0], sc[:, 1], sc[:, 2]; bg = np.median(v)
        m = (v > bg + 0.5 * (v.max() - bg)) & (x > 1100)
        if v.max() - bg < 80 or not m.any():
            print(time.strftime("%H:%M:%S"), "no spot (max %.0f)" % v.max(), flush=True)
            quit_ = draw(trail, v.max(), "NO SPOT IN RANGE - move back toward the last position", (0, 0, 255)); continue
        w = v[m] - bg; cx, cy = int((x[m] * w).sum() / w.sum()), int((y[m] * w).sum() / w.sum())
        print(time.strftime("%H:%M:%S"), "scan: spot centroid", cx, cy, "peak %.0f" % v.max(), flush=True)
        t.cmd("set_x 2048"); t.cmd("set_y 2048"); t.cmd("amp_enable", 0.1); ramp(t, 2048, 2048, cx, cy)
        for c in ("set_fd_ %g" % a.fd, "set_a %d" % a.a, "set_n %d" % a.n, "set_phi_deg %g" % a.phi,
                  "set_dummy_toggle 0", "set_beta 0.1", "set_kp_x %g" % a.kp_x, "set_kp_y %g" % a.kp_y,
                  "set_ki_x 0", "set_ki_y 0", "set_kd_x 0", "set_kd_y 0", "set_ctrl_u_limit 150",
                  "set_control_update_mode 1", "set_ascent_thresh 1"):
            t.cmd(c, 0.02)
        t.send("dither_start"); low, pk = 0, v.max()
        for ln in t.lines(t_end - time.time()):
            if stop["now"]: break
            if not ln.startswith("dd,"): continue
            p = ln.split(",")
            try: xc, yc, mean = float(p[4]), float(p[5]), float(p[9])
            except (ValueError, IndexError): continue
            trail.append((int(xc), int(yc))); trail = trail[-400:]
            low = low + 1 if mean < bg + 0.3 * (pk - bg) else 0
            ref = mean >= bg + 0.3 * (pk - bg)
            msg = "LOCKED - move the mount slowly" if ref else "weak signal..."
            if xc < 1150: msg = "near the erratic x region - move right"
            quit_ = draw(trail, mean, msg, (0, 255, 0) if ref else (0, 200, 255))
            if quit_ or low >= 10: break
        park()
        if low >= 10: print(time.strftime("%H:%M:%S"), "lost at", trail[-1], "- rescanning", flush=True)
finally:
    park(); print("cleanup T", t.status(), flush=True)
