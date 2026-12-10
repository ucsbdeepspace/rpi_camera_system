#!/usr/bin/env python3
"""T actuator hysteresis from the photodiode: slow forward/back passes through the coupling
spot along x (y held) and along y (x held), raw PD streamed (`adc_stream_start 1`).
The peak position shift between the two directions of a pass = hysteresis at that span.

Scan + fit to find the spot, amp on at 2048, ramp to the start, then step --step counts
every --dwell s from centre-span to centre+span and back (--passes times), averaging the
PD samples that arrive in the second half of each dwell. Repeats for each --span.
Cleanup: `!`, stop, adc_stream_stop, full ROI, ramp to 2048, amp off.

    python3 t_fta_controller/hysteresis_pass.py --spans 60,150
    python3 t_fta_controller/hysteresis_pass.py --dither --dwell 0.15 --step 5

--dither: run the fd 200 / a 20 lock-in dither at kp 0 during the passes (set_x/set_y move
its centre) and read the PD from the dd cycle mean instead of the raw stream -- shows how
much the dither itself frees the stiction.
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
from acquire_track import TLink, T_PORT, BAUD, grid_scan, ramp, lockin_setup  # noqa: E402
from types import SimpleNamespace  # noqa: E402
from map_rx_to_t import fit  # noqa: E402

RES = os.path.join(os.path.dirname(HERE), "results")


def peak_pos(pos, v):
    """Peak of a 1-D pass: Gaussian+background fit, fallback to the top-25% centroid."""
    from scipy.optimize import curve_fit
    g = lambda x, P, x0, w, b: b + P * np.exp(-2 * (x - x0) ** 2 / w ** 2)  # noqa: E731
    i = np.argmax(v)
    try:
        p, _ = curve_fit(g, pos, v, p0=[v.max() - v.min(), pos[i], 40, v.min()], maxfev=5000)
        if pos.min() <= p[1] <= pos.max():
            return p[1], abs(p[2]), p[0]
    except Exception:
        pass
    k = v >= np.percentile(v, 75)
    return np.sum(pos[k] * v[k]) / np.sum(v[k]), np.nan, v.max()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--window", default="1515,2030,1835,2350")
    ap.add_argument("--scan-step", type=int, default=15)
    ap.add_argument("--spans", default="60,150", help="half-widths of the passes (counts)")
    ap.add_argument("--step", type=int, default=3)
    ap.add_argument("--dwell", type=float, default=0.02)
    ap.add_argument("--passes", type=int, default=2)
    ap.add_argument("--dither", action="store_true")
    ap.add_argument("--fd", type=float, default=200)
    ap.add_argument("--a", type=int, default=20)
    a = ap.parse_args()
    win = [int(v) for v in a.window.split(",")]
    spans = [int(v) for v in a.spans.split(",")]
    t0 = time.time()
    events, rows = [], []          # rows: axis(0 x/1 y), span, pass, dir(+1/-1), pos, pd_mean, n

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
        t.cmd("adc_stream_stop", 0.1)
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
        vals = []
        for ln in t.lines(secs):
            if a.dither and ln.startswith("dd,"):
                try:
                    vals.append(float(ln.split(",")[9]))
                except (ValueError, IndexError):
                    pass
            elif not a.dither and ln.startswith("a "):
                try:
                    vals.append(float(ln[2:]))
                except ValueError:
                    pass
        return vals

    spot = None
    try:
        st = t.status()
        log("T %s" % st)
        if st is None or st[3]:
            raise RuntimeError("T not idle")
        sc = grid_scan(t, win, a.scan_step, log)
        spot, e, rr = fit(sc)
        log("spot P0 %.0f at (%.1f,%.1f)" % (spot[0], spot[1], spot[2]))
        if spot[0] < 200:
            raise RuntimeError("no beam in the window")
        cx, cy = int(round(spot[1])), int(round(spot[2]))
        t.cmd("set_x 2048")
        t.cmd("set_y 2048")
        t.cmd("amp_enable", 0.05)
        ramp(t, 2048, 2048, cx, cy)
        if a.dither:
            lockin_setup(t, SimpleNamespace(fd=a.fd, a=a.a, n=int(round(1600 / a.fd)), phi=123, beta=0.1,
                                            kp=0, ki=0, kd=0, max_delta=10, grad_thresh=0))
            t.cmd("set_x %d" % cx, 0.01)
            t.cmd("set_y %d" % cy, 0.01)
            t.send("dither_start")
            collect(0.5)
        else:
            t.cmd("adc_stream_start 1", 0.1)
        x, y = cx, cy
        for axis in (0, 1):
            for span in spans:
                c = cx if axis == 0 else cy
                lo, hi = c - span, c + span
                # go to the start of the pass from below, slowly
                if axis == 0:
                    ramp(t, x, y, lo, cy, step=5)
                    x, y = lo, cy
                else:
                    ramp(t, x, y, cx, lo, step=5)
                    x, y = cx, lo
                collect(0.2)
                for ps in range(a.passes):
                    for d, rng in ((+1, range(lo, hi + 1, a.step)), (-1, range(hi, lo - 1, -a.step))):
                        for pos in rng:
                            t.send(("set_x %d" if axis == 0 else "set_y %d") % pos)
                            collect(a.dwell / 2)
                            v = collect(a.dwell / 2)
                            rows.append((axis, span, ps, d, pos, np.mean(v) if v else np.nan, len(v)))
                        if axis == 0:
                            x = rng[-1]
                        else:
                            y = rng[-1]
                R = np.array([r for r in rows if r[0] == axis and r[1] == span])
                out = []
                for ps in range(a.passes):
                    for d in (+1, -1):
                        k = (R[:, 2] == ps) & (R[:, 3] == d) & np.isfinite(R[:, 5])
                        out.append(peak_pos(R[k, 4], R[k, 5])[0])
                f = np.array(out).reshape(-1, 2)
                log("%s span +-%d: peak fwd %s / back %s -> shift (fwd-back) %s"
                    % ("xy"[axis], span, np.round(f[:, 0], 1).tolist(), np.round(f[:, 1], 1).tolist(),
                       np.round(f[:, 0] - f[:, 1], 1).tolist()))
                # back to centre on this axis
                if axis == 0:
                    ramp(t, x, y, cx, cy, step=5)
                else:
                    ramp(t, x, y, cx, cy, step=5)
                x, y = cx, cy
    except RuntimeError as ex:
        log("ABORT: %s" % ex)
    finally:
        cleanup()
    stamp = time.strftime("%Y%m%dT%H%M%S", time.localtime(t0))
    p = os.path.join(RES, "hysteresis_pass_%s%s.npz" % (stamp, "_dither" if a.dither else ""))
    np.savez(p, rows=np.array(rows), rows_cols=["axis", "span", "pass", "dir", "pos", "pd", "n"],
             spot=spot if spot is not None else [], events=np.array(events, dtype=object),
             args=str(vars(a)))
    print("saved", p)


if __name__ == "__main__":
    main()
