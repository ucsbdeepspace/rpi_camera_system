#!/usr/bin/env python3
"""T actuator frequency response per axis from the photodiode, no other sensor needed.

Before each point a short lock (fd 200, phi 123, kp 0.15) finds the true peak (the scan fit is
shifted by hysteresis, and T drifts ~0.6 counts/s in x). Park T on the slope of the
coupling spot, +-off counts from that peak along one axis
(the other axis at its peak, where dP/d(other) ~ 0), run the dither at kp 0 and read the
lock-in's first harmonic (A, B) of the PD. (A,B)(+off) - (A,B)(-off) is twice the slope x
the tip motion at fd along that axis (the other axis' dither and the even terms cancel).
Dividing by the Gaussian-fit slope at off gives the motion per commanded count (a_eff) and
its phase. Repeat for each fd (N = Fs/fd, Fs ~1600) and amplitude.

    python3 t_fta_controller/dither_freq_response.py --fds 15,20,...,200 --amps 5,10

Cleanup: `!`, stop, full ROI, ramp to 2048, amp off.
"""
import argparse
import os
import signal
import sys
import time
from types import SimpleNamespace

import numpy as np
import serial

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "rx_pmw"))
from acquire_track import TLink, T_PORT, BAUD, grid_scan, ramp, lockin_setup  # noqa: E402
from map_rx_to_t import fit  # noqa: E402

RES = os.path.join(os.path.dirname(HERE), "results")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--window", default="1515,2030,1835,2350")
    ap.add_argument("--scan-step", type=int, default=15)
    ap.add_argument("--fds", default="15,20,25,30,35,40,45,50,60,80,120,200")
    ap.add_argument("--amps", default="5,10")
    ap.add_argument("--off", type=int, default=25)
    ap.add_argument("--fs", type=float, default=1600)
    ap.add_argument("--meas", type=float, default=1.5, help="s of dd per point (min 15 cycles)")
    ap.add_argument("--lock-secs", type=float, default=1.5)
    a = ap.parse_args()
    win = [int(v) for v in a.window.split(",")]
    fds = [float(v) for v in a.fds.split(",")]
    amps = [int(v) for v in a.amps.split(",")]
    t0 = time.time()
    events, rows = [], []    # axis, amp, fd, N, side(+1/-1), A, B, mean, xc, yc, n

    def log(m):
        events.append((time.time(), m))
        print("[%6.2f] %s" % (time.time() - t0, m), flush=True)

    ts = serial.Serial(T_PORT, BAUD, timeout=0.002)
    time.sleep(0.3)
    ts.reset_input_buffer()
    t = TLink(ts)
    done = {"clean": False}

    def cleanup(*_):
        if done["clean"]:
            return
        done["clean"] = True
        t.estop()
        t.cmd("stop", 0.1)
        t.cmd("set_roi 95 95 4000 4000", 0.05)
        st = t.status()
        if st:
            ramp(t, st[1], st[2], 2048, 2048)
        t.cmd("amp_disable", 0.1)
        log("cleanup: T %s" % t.status())

    def on_sig(*_):
        log("signal -- stopping")
        cleanup()
        sys.exit(1)

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    def dd_lines(secs):
        out = []
        for ln in t.lines(secs):
            if ln.startswith("dd,"):
                try:
                    out.append([float(v) for v in ln.split(",")[1:11]])
                except ValueError:
                    pass
        return np.array(out).reshape(-1, 10)

    spot = None
    try:
        st = t.status()
        log("T %s" % st)
        if st is None or st[3]:
            raise RuntimeError("T not idle")
        sc = grid_scan(t, win, a.scan_step, log)
        spot, e, rr = fit(sc)
        log("spot P0 %.0f at (%.1f,%.1f) radii %.1f/%.1f bg %.0f"
            % (spot[0], spot[1], spot[2], abs(spot[3]), abs(spot[4]), spot[5] if len(spot) > 5 else 0))
        if spot[0] < 200:
            raise RuntimeError("no beam in the window")
        cx, cy = int(round(spot[1])), int(round(spot[2]))
        t.cmd("set_roi 95 95 4000 4000", 0.05)
        t.cmd("set_x 2048")
        t.cmd("set_y 2048")
        t.cmd("amp_enable", 0.05)
        ramp(t, 2048, 2048, cx, cy)
        x, y = cx, cy
        LOCK = SimpleNamespace(fd=200, a=20, n=8, phi=123, beta=0.1, kp=0.15, ki=0, kd=0,
                               max_delta=10, grad_thresh=0)
        for axis in (0, 1):
            for amp in amps:
                for fd in fds:
                    n = int(round(a.fs / fd))
                    res = []
                    for side in (+1, -1):
                        t.cmd("stop", 0.03)
                        ramp(t, x, y, cx, cy, step=5)
                        lockin_setup(t, LOCK)
                        t.cmd("set_x %d" % cx, 0.01)
                        t.cmd("set_y %d" % cy, 0.01)
                        t.send("dither_start")
                        L = dd_lines(a.lock_secs)
                        if len(L) < 6 or np.median(L[-6:, 8]) < 0.6 * spot[0]:
                            raise RuntimeError("lock failed (%s)" % (L[-6:, 8].tolist() if len(L) else "no dd"))
                        cx, cy = int(round(np.median(L[-6:, 3]))), int(round(np.median(L[-6:, 4])))
                        px = cx + side * a.off if axis == 0 else cx
                        py = cy + side * a.off if axis == 1 else cy
                        # move while the fd 200 dither runs (kp 0): it frees the stiction,
                        # so the tip really goes to the park point
                        t.cmd("set_kp_x 0", 0.01)
                        t.cmd("set_kp_y 0", 0.01)
                        for k in range(1, 6):
                            t.cmd("set_x %d" % round(cx + (px - cx) * k / 5), 0.01)
                            t.cmd("set_y %d" % round(cy + (py - cy) * k / 5), 0.01)
                            dd_lines(0.06)
                        P = dd_lines(0.4)
                        park_mean = np.median(P[:, 8]) if len(P) else np.nan
                        t.cmd("stop", 0.03)
                        x, y = px, py
                        cfg = SimpleNamespace(fd=fd, a=amp, n=n, phi=0, beta=0.1, kp=0, ki=0, kd=0,
                                              max_delta=10, grad_thresh=0)
                        lockin_setup(t, cfg)
                        t.cmd("set_x %d" % px, 0.01)
                        t.cmd("set_y %d" % py, 0.01)
                        t.send("dither_start")
                        dd_lines(0.4 + 8 / fd)
                        D = dd_lines(max(a.meas, 15 / fd))
                        if len(D) < 3:
                            raise RuntimeError("no dd at fd %g" % fd)
                        A, B, m = np.median(D[:, 6]), np.median(D[:, 7]), np.median(D[:, 8])
                        rows.append((axis, amp, fd, n, side, A, B, m, np.median(D[:, 3]),
                                     np.median(D[:, 4]), len(D)))
                        res.append((A, B, m, park_mean))
                    dA = (res[0][0] - res[1][0]) / 2
                    dB = (res[0][1] - res[1][1]) / 2
                    log("%s a %2d fd %5.1f N %3d @(%d,%d): dAB %+7.1f %+7.1f |%.1f| %4.0f deg  mean +%.0f/-%.0f"
                        "  (parked at fd200 +%.0f/-%.0f)"
                        % ("xy"[axis], amp, fd, n, cx, cy, dA, dB, np.hypot(dA, dB),
                           np.degrees(np.arctan2(dB, dA)), res[0][2], res[1][2], res[0][3], res[1][3]))
                t.cmd("stop", 0.03)
                ramp(t, x, y, cx, cy, step=5)
                x, y = cx, cy
    except RuntimeError as ex:
        log("ABORT: %s" % ex)
    finally:
        cleanup()
    stamp = time.strftime("%Y%m%dT%H%M%S", time.localtime(t0))
    p = os.path.join(RES, "dither_freq_response_%s.npz" % stamp)
    np.savez(p, rows=np.array(rows),
             rows_cols=["axis", "amp", "fd", "N", "side", "A", "B", "mean", "xc", "yc", "n"],
             spot=spot if spot is not None else [], events=np.array(events, dtype=object),
             args=str(vars(a)))
    print("saved", p)


if __name__ == "__main__":
    main()
