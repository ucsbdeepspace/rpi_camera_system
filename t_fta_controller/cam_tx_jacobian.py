#!/usr/bin/env python3
"""Measure how the TX beam moves on the ASI290 per TX DAC count (Jacobian J, px/count),
amp on, +-D about (2048, 2048) per axis, each point bracketed by centre grabs. Then the
camera can steer a mount: to put the coupling peak at TX p_des, move the at-rest spot to
cam_now + J (p_now - p_des).  Cleanup: ramp to 2048, amp off.

    python3 t_fta_controller/cam_tx_jacobian.py [D=600]
"""
import sys, os, time, json, numpy as np, serial, zwoasi as asi, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from acquire_track import TLink, T_PORT, BAUD, ramp  # noqa: E402
D = int(sys.argv[1]) if len(sys.argv) > 1 else 600
asi.init("/usr/local/lib/libASICamera2.so"); cam = asi.Camera(0)
cam.set_image_type(asi.ASI_IMG_RAW16); cam.set_control_value(asi.ASI_GAIN, 0)
cam.set_control_value(asi.ASI_BANDWIDTHOVERLOAD, 80); cam.set_control_value(asi.ASI_EXPOSURE, 32)
def grab(n=5):
    c = []
    for _ in range(n + 1):
        f = cam.capture(initial_sleep=0.05).astype(float); bg = np.median(f)
        g = cv2.GaussianBlur(f - bg, (0, 0), 6); m = g > 0.3 * g.max(); ys, xs = np.nonzero(m); w = g[m]
        c.append(((xs * w).sum() / w.sum(), (ys * w).sum() / w.sum()))
    return np.mean(c[1:], axis=0)
ts = serial.Serial(T_PORT, BAUD, timeout=0.002); time.sleep(0.3); ts.reset_input_buffer(); t = TLink(ts)
pts = {}
try:
    st = t.status()
    if st is None or st[3]: raise SystemExit("T not idle")
    pts["rest_off"] = grab()
    t.cmd("set_x 2048"); t.cmd("set_y 2048"); t.cmd("amp_enable", 0.3); time.sleep(0.5)
    cur = (2048, 2048)
    for name, (x, y) in [("c0", (2048, 2048)), ("x+", (2048 + D, 2048)), ("c1", (2048, 2048)), ("x-", (2048 - D, 2048)),
                         ("c2", (2048, 2048)), ("y+", (2048, 2048 + D)), ("c3", (2048, 2048)), ("y-", (2048, 2048 - D)),
                         ("c4", (2048, 2048))]:
        ramp(t, cur[0], cur[1], x, y, step=5); cur = (x, y); time.sleep(0.6)
        pts[name] = grab(); print(name, x, y, np.round(pts[name], 2), flush=True)
finally:
    t.estop(); t.cmd("stop", 0.1); t.cmd("set_roi 95 95 4000 4000", 0.05)
    st = t.status()
    if st: ramp(t, st[1], st[2], 2048, 2048, step=5)
    t.cmd("amp_disable", 0.1); print("cleanup T", t.status(), flush=True); cam.close()
P = {k: np.asarray(v) for k, v in pts.items()}
Jx = (P["x+"] - P["x-"]) / (2 * D); Jy = (P["y+"] - P["y-"]) / (2 * D)
J = np.column_stack([Jx, Jy]); print("rest (amp off)", np.round(P["rest_off"], 2), " centre drift", np.round(P["c4"] - P["c0"], 2))
print("J px/count (cols TX x, TX y):\n", np.round(J, 4))
out = os.path.join(HERE, "..", "results", "cam_tx_jacobian_%s.json" % time.strftime("%Y%m%dT%H%M%S"))
json.dump(dict(D=D, J=J.tolist(), points={k: v.tolist() for k, v in P.items()}), open(out, "w"), indent=1); print("saved", out)
