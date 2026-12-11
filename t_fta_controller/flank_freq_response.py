#!/usr/bin/env python3
"""T frequency response from the photodiode, no lock needed: park on the flank of the
coupling spot and dither at each fd with kp 0.

At a fixed park point the PD's first harmonic |(A, B)| = slope x tip amplitude, so |AB| vs
fd is the tip's response shape directly; dividing by (scan slope x a) gives a_eff (tip
counts per commanded count, ~1 well below resonance). Phase = arg(A + iB), unwrapped
(includes the lock-in's own sample delay, so only its changes mean anything).

Grid scan -> pick a point on the +x flank (on the peak row) and on the +y flank (on the
peak column) where the scan reads ~--frac of the peak. Amp on, ramp there, then for each fd
(descending): stop, lockin_setup(fd, a, N = round(fs/fd), phi 0, kp 0), dither_start,
discard 0.3 s + 8 cycles, median A, B, mean over max(--meas, 15 cycles). The first fd is
repeated at the end to check the park point didn't move.
Cleanup: `!`, stop, full ROI, ramp to 2048, amp off.

    python3 t_fta_controller/flank_freq_response.py --window 1000,1000,2200,2900 --a 60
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
from acquire_track import TLink, T_PORT, BAUD, grid_scan, ramp, lockin_setup  # noqa: E402

RES = os.path.join(os.path.dirname(HERE), "results")


def flank(sc, axis, frac):
    """(park point, slope ADC/count) on the + side of the peak along `axis`."""
    v, x, y = sc[:, 0], sc[:, 1], sc[:, 2]
    i = np.argmax(v)
    on = (y == y[i]) if axis == 0 else (x == x[i])
    pos = (x if axis == 0 else y)[on]
    val = v[on]
    o = np.argsort(pos)
    pos, val = pos[o], val[o]
    p0 = pos[np.argmax(val)]
    side = pos > p0
    k = np.argmin(np.abs(val[side] - frac * v.max()))
    pp = pos[side][k]
    j = np.where(pos == pp)[0][0]
    slope = (val[j + 1] - val[j - 1]) / (pos[j + 1] - pos[j - 1])
    park = (pp, y[i]) if axis == 0 else (x[i], pp)
    return park, slope, val[j]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--window", default="1000,1000,2200,2900")
    ap.add_argument("--scan-step", type=int, default=25)
    ap.add_argument("--fds", default="400,300,200,150,120,100,80,70,60,50,45,40,35,30,25,20,15")
    ap.add_argument("--a", type=int, default=60)
    ap.add_argument("--frac", type=float, default=0.5)
    ap.add_argument("--fs", type=float, default=1600)
    ap.add_argument("--meas", type=float, default=1.0)
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    fds = [float(f) for f in a.fds.split(",")]
    fds = fds + [fds[0]]
    t0 = time.time()
    events, rows = [], []          # axis, fd, N, A, B, mean, n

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

    def collect(secs):
        out = []
        for ln in t.lines(secs):
            if ln.startswith("dd,"):
                f = ln.split(",")
                try:
                    out.append((float(f[7]), float(f[8]), float(f[9])))
                except (ValueError, IndexError):
                    pass
        return np.array(out).reshape(-1, 3)

    sc, parks = None, {}
    try:
        st = t.status()
        log("T %s" % st)
        if st is None or st[3]:
            raise RuntimeError("T not idle")
        sc = grid_scan(t, [int(v) for v in a.window.split(",")], a.scan_step, log)
        log("scan peak %.0f at (%d,%d)" % (sc[:, 0].max(), *sc[np.argmax(sc[:, 0]), 1:]))
        if sc[:, 0].max() < 300:
            raise RuntimeError("no beam in the window")
        t.cmd("set_x 2048")
        t.cmd("set_y 2048")
        t.cmd("amp_enable", 0.05)
        x, y = 2048, 2048
        for axis in (0, 1):
            (px, py), slope, v0 = flank(sc, axis, a.frac)
            parks[axis] = (px, py, slope, v0)
            log("%s flank: park (%d,%d), scan %.0f, slope %.2f ADC/count"
                % ("xy"[axis], px, py, v0, slope))
            ramp(t, x, y, int(px), int(py), step=5)
            x, y = int(px), int(py)
            time.sleep(0.3)
            for fd in fds:
                n = max(4, int(round(a.fs / fd)))
                t.cmd("stop", 0.05)
                lockin_setup(t, SimpleNamespace(fd=fd, a=a.a, n=n, phi=0, beta=0.1, kp=0, ki=0, kd=0,
                                                max_delta=10, grad_thresh=0))
                t.cmd("set_x %d" % x, 0.01)
                t.cmd("set_y %d" % y, 0.01)
                t.send("dither_start")
                collect(0.3 + 8 / fd)
                L = collect(max(a.meas, 15 / fd))
                if len(L) == 0:
                    log("  fd %g: no dd" % fd)
                    continue
                A, B, m = np.median(L, axis=0)
                rows.append((axis, fd, n, A, B, m, len(L)))
                ae = np.hypot(A, B) / abs(slope * a.a) if slope else np.nan
                log("  %s fd %5g N %3d: |AB| %7.1f  phase %6.1f  mean %6.0f  a_eff %.3f  (n %d)"
                    % ("xy"[axis], fd, n, np.hypot(A, B), np.degrees(np.arctan2(B, A)), m, ae, len(L)))
            t.cmd("stop", 0.05)
    except RuntimeError as ex:
        log("ABORT: %s" % ex)
    finally:
        cleanup()
    stamp = time.strftime("%Y%m%dT%H%M%S", time.localtime(t0))
    p = os.path.join(RES, "flank_freq_response_%s%s.npz" % (stamp, "_" + a.label if a.label else ""))
    np.savez(p, rows=np.array(rows), rows_cols=["axis", "fd", "N", "A", "B", "mean", "n"],
             scan=sc if sc is not None else [], parks=np.array([parks.get(0, ()), parks.get(1, ())],
                                                              dtype=object),
             events=np.array(events, dtype=object), args=str(vars(a)))
    print("saved", p)


if __name__ == "__main__":
    main()
