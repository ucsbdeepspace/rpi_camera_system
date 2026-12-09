#!/usr/bin/env python3
"""Dither-shape matrix: what gradient does T's lock-in report for a known beam offset?

T: grid_scan + fit, park on the peak, run the lock-in with kp = 0 (mode 1, so the centre
never moves; set_x/set_y at the peak). RX: closed-loop hold, stepped to known offsets.
The beam offset at T is M @ (measured RX offset), M from map_rx_to_t. For each offset the
raw (pre-phi) lock-in coefficients A, B are averaged; shifts are taken against the mean of
the centre holds either side (cancels the slow T-side drift).

Fit [A, B]^T = G d (d = beam offset at T, counts). The firmware applies R(phi) to (A, B)
and then per-axis kp; good tracking needs kp * R(phi) * G ~ a positive multiple of the
identity. Reports G, the phi that best diagonalises R(phi) G, and the residual cross terms.

    python3 rx_pmw/dither_shape.py --offsets 4,8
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
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "t_fta_controller"))
from acquire_track import TLink, T_PORT, BAUD, grid_scan, ramp, lockin_setup, DD_COLS  # noqa: E402
from map_rx_to_t import RX, RX_PORT, RX_GAINS, OUT_LIMIT, fit  # noqa: E402
from track_circle import load_M, RES, gn_apply, GN_DEFAULTS  # noqa: E402


def rot(phi_deg):
    c, s = np.cos(np.radians(phi_deg)), np.sin(np.radians(phi_deg))
    return np.array([[c, -s], [s, c]])        # firmware: Ap = c A - s B, Bp = s A + c B


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--window", default="1515,2030,1835,2350")
    ap.add_argument("--step", type=int, default=15)
    ap.add_argument("--offsets", default="4,8", help="RX ROM counts, each tested +- on each axis")
    ap.add_argument("--settle", type=float, default=0.8)
    ap.add_argument("--dwell", type=float, default=2.0)
    ap.add_argument("--fd", type=float, default=200)
    ap.add_argument("--a", type=int, default=20)
    ap.add_argument("--n", type=int, default=8)
    ap.add_argument("--phi", type=float, default=123)
    ap.add_argument("--beta", type=float, default=0.1)
    ap.add_argument("--lock-kp", type=float, default=0.05, help="kp while locking, before freezing")
    ap.add_argument("--lock-secs", type=float, default=4.0)
    a = ap.parse_args()
    a.kp, a.ki, a.kd, a.max_delta, a.grad_thresh = a.lock_kp, 0.0, 0.0, 2.0, 1
    win = [int(v) for v in a.window.split(",")]
    offs = [int(v) for v in a.offsets.split(",")]
    M, mfile = load_M()
    t0 = time.time()
    events, dd = [], []

    def log(m):
        events.append((time.time(), m))
        print("[%6.2f] %s" % (time.time() - t0, m), flush=True)

    rx = RX(RX_PORT)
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
        rx.watch = False
        for c in ("stop_sine", "set_mode open_loop", "set_axis2 0", "set_y 2048", "set_x 2048",
                  "amp_disable", "sensor_stop", "sensor_report 10"):
            rx.cmd(c, wait=0.15)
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
            if rx.rail:
                raise RuntimeError("RX railing")

    pts = []          # (k, plan_rx, plan_ry, meas_rx, meas_ry, A, B, sdA, sdB, mean, xc, yc, n)
    spot = None
    cy = cx = None
    try:
        st = t.status()
        log("T %s" % st)
        if st is None or st[3]:
            raise RuntimeError("T not idle")
        for reg in ("2a", "0d"):
            r = rx.cmd("pmw_reg " + reg, "pmw_reg", 1.0) or ""
            if "0x00" not in r:
                raise RuntimeError("RX sensor not in ROM / 0x0D=00: %s" % r)
        for c in ["sensor_report 0", "sensor_start 3300", "pmw_axis y -", "pmw_axis2 x"] + RX_GAINS + [
                "set_out_limit %d" % OUT_LIMIT, "set_y 2048", "set_x 2048"]:
            if rx.cmd(c, "OK", 1.0) is None:
                raise RuntimeError("RX no OK to %s" % c)
        rx.cmd("amp_enable", "OK amp_enabled", 1.0)
        rx.cmd("sensor_report 13")
        time.sleep(2.0)
        b = rx.recent(0.6)
        cy, cx = int(round(np.median(b[:, 1]))), int(round(np.median(b[:, 2])))
        rx.cmd("set_axis2 1", "OK")
        rx.cmd("set_target_x %d" % cy, "OK")
        if rx.cmd("set_mode closed_loop", "mode=closed_loop", 1.5) is None:
            raise RuntimeError("RX did not engage")
        rx.watch = True
        log("RX holding ry=%d rx=%d" % (cy, cx))
        time.sleep(1.0)
        sc = grid_scan(t, win, a.step, log)
        spot, e, rr = fit(sc)
        log("spot P0 %.0f at (%.1f,%.1f) radii %.1f/%.1f th %.0f deg res %.0f%%"
            % (spot[0], spot[1], spot[2], abs(spot[3]), abs(spot[4]), np.degrees(spot[5]) % 180, 100 * rr))
        if spot[0] < 200:
            raise RuntimeError("no beam in the window")
        px, py = int(round(spot[1])), int(round(spot[2]))
        t.cmd("set_x 2048")
        t.cmd("set_y 2048")
        t.cmd("amp_enable", 0.05)
        ramp(t, 2048, 2048, px - 40, py + 40)
        ramp(t, px - 40, py + 40, px, py, step=10)
        lockin_setup(t, a)
        gn_apply(t, [], log)
        t.cmd("set_x %d" % px, 0.01)
        t.cmd("set_y %d" % py, 0.01)
        t.send("dither_start")
        log("dither at (%d,%d), phi %g, locking with kp %g" % (px, py, a.phi, a.lock_kp))
        pump(a.lock_secs)
        t.cmd("set_kp_x 0", 0.02)
        t.cmd("set_kp_y 0", 0.02)
        pump(1.0)
        r = np.array(dd[-10:])
        log("frozen (kp=0) at (%.0f,%.0f), mean %.0f" % (r[-1, 4], r[-1, 5], r[:, 9].mean()))
        seq = [(0, 0)]
        for o in offs:
            for d in ((o, 0), (-o, 0), (0, o), (0, -o)):
                seq += [d, (0, 0)]
        for k, (drx, dry) in enumerate(seq):
            rx.cmd("set_target_x %d" % (cy + dry), "OK")
            rx.cmd("set_target_y %d" % (cx + drx), "OK")
            pump(a.settle)
            s0 = time.time()
            pump(a.dwell)
            s1 = time.time()
            r = np.array([v for v in dd if s0 <= v[0] <= s1])
            q = rx.recent(s1 - s0)
            mrx, mry = np.mean(q[:, 2]) - cx, np.mean(q[:, 1]) - cy
            pts.append((k, drx, dry, mrx, mry, r[:, 7].mean(), r[:, 8].mean(), r[:, 7].std(),
                        r[:, 8].std(), r[:, 9].mean(), r[:, 4].mean(), r[:, 5].mean(), len(r)))
            q_ = pts[-1]
            log("RX (%+d,%+d) meas (%+.2f,%+.2f) | A %+7.2f sd %.1f  B %+7.2f sd %.1f  mean %.0f  T (%.0f,%.0f) n %d"
                % (drx, dry, mrx, mry, q_[5], q_[7], q_[6], q_[8], q_[9], q_[10], q_[11], len(r)))
    except RuntimeError as ex:
        log("ABORT: %s" % ex)
    finally:
        cleanup()
        rxrows = np.array(rx.rows).reshape(-1, 8)
        rx.close()

    P = np.array(pts)
    stamp = time.strftime("%Y%m%dT%H%M%S", time.localtime(t0))
    p = os.path.join(RES, "dither_shape_%s.npz" % stamp)
    out = dict(pts=P, pts_cols=["k", "plan_rx", "plan_ry", "meas_rx", "meas_ry", "A", "B", "sdA", "sdB",
                                "mean", "xc", "yc", "n"],
               dd=np.array(dd).reshape(-1, len(DD_COLS)), dd_cols=DD_COLS, rx_tel=rxrows, M=M,
               spot=spot if spot is not None else [], events=np.array(events, dtype=object),
               args=str(vars(a)))
    if len(P) >= 3 and len(P) % 2 == 1:
        D, Y = [], []
        for i in range(1, len(P) - 1, 2):
            base = (P[i - 1, 5:7] + P[i + 1, 5:7]) / 2
            bm = (P[i - 1, 3:5] + P[i + 1, 3:5]) / 2
            D.append(M @ (P[i, 3:5] - bm))       # beam offset at T (x, y) relative to centre holds
            Y.append(P[i, 5:7] - base)
        D, Y = np.array(D), np.array(Y)
        G = np.linalg.lstsq(D, Y, rcond=None)[0].T            # Y^T = G D^T
        res = Y - D @ G.T
        print("\nbeam offsets at T (x,y) and gradient shifts (A,B):")
        for d, y in zip(D, Y):
            print("  d (%+6.1f,%+6.1f) -> dA %+7.2f dB %+7.2f" % (*d, *y))
        print("G (raw A,B per T count of beam offset; columns x, y):\n", np.round(G, 3))
        print("fit residual rms %.2f (A,B units)" % res.std())
        print("|col x| %.3f at %.0f deg, |col y| %.3f at %.0f deg (angle in the A-B plane); angle between %.0f deg"
              % (np.hypot(*G[:, 0]), np.degrees(np.arctan2(G[1, 0], G[0, 0])),
                 np.hypot(*G[:, 1]), np.degrees(np.arctan2(G[1, 1], G[0, 1])),
                 (np.degrees(np.arctan2(G[1, 1], G[0, 1]) - np.arctan2(G[1, 0], G[0, 0]) * 180 / np.pi)) % 360))
        best = None
        for phi in np.arange(0, 360, 1.0):
            H = rot(phi) @ G
            if H[0, 0] <= 0 or H[1, 1] <= 0:
                continue
            c = (abs(H[0, 1]) + abs(H[1, 0])) / (H[0, 0] + H[1, 1])
            if best is None or c < best[0]:
                best = (c, phi, H)
        for phi in (a.phi, 160):
            H = rot(phi) @ G
            print("phi %3.0f: R G =\n%s" % (phi, np.round(H, 3)))
        if best:
            print("best phi %.0f: R G =\n%s  (cross/diag %.2f)" % (best[1], np.round(best[2], 3), best[0]))
        print("full correction K = inv(G) (so K @ (A,B) = beam offset):\n", np.round(np.linalg.inv(G), 3))
        out.update(D=D, Y=Y, G=G, best_phi=best[1] if best else np.nan)
        # absolute fit with a power term: [A,B] = c0 + k*P + Gp d  (A showed a power bias, 12-09)
        Dabs = (M @ (P[:, 3:5] - P[0, 3:5]).T).T
        X = np.c_[np.ones(len(P)), P[:, 9], Dabs]
        C = np.linalg.lstsq(X, P[:, 5:7], rcond=None)[0]       # rows: c0, k, dx, dy
        Gp = C[2:].T
        rp = P[:, 5:7] - X @ C
        print("\nwith power term: A = %+.2f %+.2fe-3*P ; B = %+.2f %+.2fe-3*P ; rms %.2f"
              % (C[0, 0], 1e3 * C[1, 0], C[0, 1], 1e3 * C[1, 1], rp.std()))
        print("Gp:\n", np.round(Gp, 3))
        bp = None
        for phi in np.arange(0, 360, 1.0):
            H = rot(phi) @ Gp
            if H[0, 0] > 0 and H[1, 1] > 0:
                c = (abs(H[0, 1]) + abs(H[1, 0])) / (H[0, 0] + H[1, 1])
                if bp is None or c < bp[0]:
                    bp = (c, phi, H)
        for phi in (a.phi, 160, bp[1]):
            print("phi %3.0f: R Gp =\n%s" % (phi, np.round(rot(phi) @ Gp, 3)))
        print("best phi with power term: %.0f (cross/diag %.2f)" % (bp[1], bp[0]))
        out.update(C_power=C, Gp=Gp, best_phi_p=bp[1])
    np.savez(p, **out)
    print("saved", p)


if __name__ == "__main__":
    main()
