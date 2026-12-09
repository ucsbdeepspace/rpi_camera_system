#!/usr/bin/env python3
"""Per-axis dither phase/amplitude on T: how do the lock-in's raw A, B respond to T's own
centre being offset in x and in y?

Lock (kp --lock-kp, phi --phi), freeze (kp 0, dither on), then step T's centre with
set_x/set_y (they move the lock-in centre live) through C,+x,C,-x,C,+y,C,-y at each
--offsets amplitude, short dwells, re-locking between repeats so beam drift can't build up.

With x = a cos(wt), y = a sin(wt) and per-axis lag/attenuation (theta, a_eff):
    A = gx ax cos(thx) - gy ay sin(thy),   B = gx ax sin(thx) + gy ay cos(thy)
so the response matrix Mt (columns: T +x, T +y) has column x at angle thx and column y at
angle thy + 90 deg. A single phi rotation decouples only if thx == thy.
Reports Mt, thx, thy, |cols|, the cross/diag of R(phi) Mt for a few phi, and the matrix
G = -inv(Mt) * s (s = mean |diag Mt|) that would replace the phi rotation (gn_mat).

    python3 t_fta_controller/dither_phase.py
"""
import argparse
import os
import signal
import sys
import time

import numpy as np
import serial

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "rx_pmw"))
from acquire_track import TLink, T_PORT, BAUD, grid_scan, ramp, lockin_setup, DD_COLS  # noqa: E402
from map_rx_to_t import fit  # noqa: E402
from track_circle import gn_apply, GN_DEFAULTS, RES  # noqa: E402


def rot(phi_deg):
    c, s = np.cos(np.radians(phi_deg)), np.sin(np.radians(phi_deg))
    return np.array([[c, -s], [s, c]])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--window", default="1515,2030,1835,2350")
    ap.add_argument("--step", type=int, default=15)
    ap.add_argument("--offsets", default="5,10")
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--dwell", type=float, default=0.6)
    ap.add_argument("--settle", type=float, default=0.15, help="skip this long after each move")
    ap.add_argument("--relock", type=float, default=1.5)
    ap.add_argument("--fd", type=float, default=200)
    ap.add_argument("--a", type=int, default=20)
    ap.add_argument("--n", type=int, default=8)
    ap.add_argument("--phi", type=float, default=123)
    ap.add_argument("--beta", type=float, default=0.1)
    ap.add_argument("--lock-kp", type=float, default=0.15)
    ap.add_argument("--meas-fd", type=float, default=None,
                    help="measure at this dither frequency (lock still at --fd/--a/--n/--phi); "
                         "each repeat: lock at fd, stop, restart at meas-fd with kp 0")
    ap.add_argument("--meas-a", type=int, default=None)
    ap.add_argument("--meas-n", type=int, default=None)
    ap.add_argument("--tcmd", action="append", default=[], help="extra gn_* setup (e.g. gn_ay 2)")
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    a.kp, a.ki, a.kd, a.max_delta, a.grad_thresh = a.lock_kp, 0.0, 0.0, 10.0, 1
    win = [int(v) for v in a.window.split(",")]
    offs = [int(v) for v in a.offsets.split(",")]
    t0 = time.time()
    events, dd, dwells = [], [], []      # dwells: (rep, amp, dx, dy, xc, yc, t_start, t_end)

    def log(m):
        events.append((time.time(), m))
        print("[%6.2f] %s" % (time.time() - t0, m), flush=True)

    ts = serial.Serial(T_PORT, BAUD, timeout=0.005)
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
        for c in GN_DEFAULTS:
            t.cmd(c, 0.05)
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

    def pump(secs):
        for ln in t.lines(secs):
            if ln.startswith("dd,"):
                try:
                    dd.append([time.time()] + [float(v) for v in ln.split(",")[1:11]])
                except ValueError:
                    pass

    def centre():
        r = np.array(dd[-6:])
        return int(round(np.median(r[:, 4]))), int(round(np.median(r[:, 5]))), float(np.median(r[:, 9]))

    spot = None
    try:
        st = t.status()
        log("T %s" % st)
        if st is None or st[3]:
            raise RuntimeError("T not idle")
        sc = grid_scan(t, win, a.step, log)
        spot, e, rr = fit(sc)
        log("spot P0 %.0f at (%.1f,%.1f) radii %.1f/%.1f" % (spot[0], spot[1], spot[2], abs(spot[3]), abs(spot[4])))
        if spot[0] < 200:
            raise RuntimeError("no beam in the window")
        px, py = int(round(spot[1])), int(round(spot[2]))
        t.cmd("set_x 2048")
        t.cmd("set_y 2048")
        t.cmd("amp_enable", 0.05)
        ramp(t, 2048, 2048, px - 40, py + 40)
        ramp(t, px - 40, py + 40, px, py, step=10)
        lockin_setup(t, a)
        gn_apply(t, a.tcmd, log)
        t.cmd("set_x %d" % px, 0.01)
        t.cmd("set_y %d" % py, 0.01)
        t.send("dither_start")
        pump(3.0)
        switch = a.meas_fd is not None
        for rep in range(a.repeats):
            if switch and rep > 0:                       # back to the lock frequency
                t.cmd("stop", 0.05)
                t.cmd("set_fd_ %g" % a.fd, 0.02)
                t.cmd("set_a %d" % a.a, 0.02)
                t.cmd("set_n %d" % a.n, 0.02)
                t.cmd("set_x %d" % xc, 0.01)
                t.cmd("set_y %d" % yc, 0.01)
                t.send("dither_start")
                pump(0.5)
            t.cmd("set_kp_x %g" % a.lock_kp, 0.02)
            t.cmd("set_kp_y %g" % a.lock_kp, 0.02)
            pump(a.relock)
            t.cmd("set_kp_x 0", 0.02)
            t.cmd("set_kp_y 0", 0.02)
            pump(0.3)
            xc, yc, pm = centre()
            if pm < 300:
                raise RuntimeError("lost the beam (mean %.0f)" % pm)
            log("rep %d: frozen at (%d,%d), mean %.0f" % (rep, xc, yc, pm))
            if switch:
                t.cmd("stop", 0.05)
                t.cmd("set_fd_ %g" % a.meas_fd, 0.02)
                t.cmd("set_a %d" % (a.meas_a if a.meas_a is not None else a.a), 0.02)
                t.cmd("set_n %d" % (a.meas_n if a.meas_n is not None else a.n), 0.02)
                t.cmd("set_x %d" % xc, 0.01)
                t.cmd("set_y %d" % yc, 0.01)
                t.send("dither_start")                   # kp is 0: centre stays put
                pump(0.3 + 60.0 / a.meas_fd)             # warmup is 50 cycles
                r = np.array(dd[-4:])
                log("  measuring at fd %g a %s: mean %.0f" % (a.meas_fd, a.meas_a, r[:, 9].mean()))
            seq = [(0, 0)]
            for o in offs:
                seq += [(o, 0), (0, 0), (-o, 0), (0, 0), (0, o), (0, 0), (0, -o), (0, 0)]
            for dx, dy in seq:
                t.cmd("set_x %d" % (xc + dx), 0.0)
                t.cmd("set_y %d" % (yc + dy), 0.0)
                pump(a.settle)
                s0 = time.time()
                pump(a.dwell)
                dwells.append((rep, max(abs(dx), abs(dy)), dx, dy, xc, yc, s0, time.time()))
            t.cmd("set_x %d" % xc, 0.0)
            t.cmd("set_y %d" % yc, 0.0)
    except RuntimeError as ex:
        log("ABORT: %s" % ex)
    finally:
        cleanup()

    D = np.array(dd).reshape(-1, len(DD_COLS))
    W = np.array(dwells, dtype=float).reshape(-1, 8)
    rows = []      # per dwell: rep, amp, dx, dy, A, B, mean, n
    for w in W:
        k = (D[:, 0] >= w[6]) & (D[:, 0] <= w[7])
        rows.append([w[0], w[1], w[2], w[3], D[k, 7].mean(), D[k, 8].mean(), D[k, 9].mean(), k.sum()]
                    if k.sum() else [w[0], w[1], w[2], w[3], np.nan, np.nan, np.nan, 0])
    R = np.array(rows).reshape(-1, 8)
    stamp = time.strftime("%Y%m%dT%H%M%S", time.localtime(t0))
    p = os.path.join(RES, "dither_phase_%s%s.npz" % (stamp, ("_" + a.label) if a.label else ""))
    out = dict(dd=D, dd_cols=DD_COLS, dwells=W, rows=R,
               rows_cols=["rep", "amp", "dx", "dy", "A", "B", "mean", "n"],
               spot=spot if spot is not None else [], events=np.array(events, dtype=object),
               args=str(vars(a)))
    # offsets relative to the bracketing centre dwells (same rep)
    X, Y, P = [], [], []
    for i in range(1, len(R) - 1):
        if R[i, 2] == 0 and R[i, 3] == 0:
            continue
        if not (R[i - 1, 2] == R[i - 1, 3] == 0 and R[i + 1, 2] == R[i + 1, 3] == 0
                and R[i - 1, 0] == R[i, 0] == R[i + 1, 0]):
            continue
        base = (R[i - 1, 4:6] + R[i + 1, 4:6]) / 2
        X.append(R[i, 2:4])
        Y.append(R[i, 4:6] - base)
        P.append((R[i - 1, 6] + R[i + 1, 6]) / 2)
    X, Y = np.array(X), np.array(Y)
    if len(X) >= 4:
        print("\nper-offset response (T offset -> dA, dB), centre-bracketed:")
        for amp in offs:
            for sgn_x, sgn_y in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                k = (X[:, 0] == sgn_x * amp) & (X[:, 1] == sgn_y * amp)
                if k.any():
                    m, sd = Y[k].mean(0), Y[k].std(0)
                    print("  T (%+3d,%+3d): dA %+6.2f (sd %.2f)  dB %+6.2f (sd %.2f)  n %d"
                          % (sgn_x * amp, sgn_y * amp, m[0], sd[0], m[1], sd[1], k.sum()))
        res = {}
        for amp in offs + ["all"]:
            k = np.ones(len(X), bool) if amp == "all" else (np.abs(X).max(1) == amp)
            Mt = np.linalg.lstsq(X[k], Y[k], rcond=None)[0].T      # (A,B) = Mt (dx,dy)
            r = Y[k] - X[k] @ Mt.T
            thx = np.degrees(np.arctan2(Mt[1, 0], Mt[0, 0]))
            thy = np.degrees(np.arctan2(Mt[1, 1], Mt[0, 1])) - 90
            # even (curvature) part: (+d) + (-d) should be ~0 for a linear response
            res[str(amp)] = Mt
            print("\noffsets %s: Mt (A,B per T count; cols x,y) =\n%s   resid rms %.2f, mean P %.0f"
                  % (amp, np.round(Mt, 4), r.std(), np.mean(P)))
            print("  col x |%.4f| at %.0f deg ; col y |%.4f| at %.0f deg -> thx %.0f, thy %.0f, "
                  "difference %.0f deg ; |y|/|x| %.2f"
                  % (np.hypot(*Mt[:, 0]), thx, np.hypot(*Mt[:, 1]), thx + 0 + (thy - thx) + 90,
                     thx, thy, (thy - thx + 180) % 360 - 180, np.hypot(*Mt[:, 1]) / np.hypot(*Mt[:, 0])))
        Mt = res["all"]
        print("\nloop matrix R(phi) * (-Mt) (want positive diagonal, small off-diagonal):")
        for phi in (90, 123, 140, 160, 180):
            H = rot(phi) @ -Mt
            print("  phi %3d: %s  cross/diag %.2f" % (phi, np.round(H, 4).tolist(),
                                                     (abs(H[0, 1]) + abs(H[1, 0])) / max(H[0, 0] + H[1, 1], 1e-9)))
        s = np.mean(np.abs(np.diag(Mt)))
        Gm = -np.linalg.inv(Mt) * s
        print("gn_mat candidate G = -inv(Mt) * %.4f:\n%s\n  -> G Mt = -%.4f * I ; per-update loop gain = kp * %.4f"
              % (s, np.round(Gm, 4), s, s))
        out.update(X=X, Y=Y, P=np.array(P), Mt=Mt, Gmat=Gm, s=s)
    np.savez(p, **out)
    print("saved", p)


if __name__ == "__main__":
    main()
