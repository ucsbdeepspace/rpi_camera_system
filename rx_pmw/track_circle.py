#!/usr/bin/env python3
"""RX drives known circles (closed loop on its PMW3389) while T tracks with the dither/ascent
lock-in. Logs both boards with host time and scores the tracking.

1. T: grid_scan (amp on only during the scan), Gaussian fit -> spot, background.
2. RX: ROM + 0x0D=00 checked, 12-09 gains, engage closed-loop hold at its current reading.
3. T: approach the peak, start the lock-in (GUI defaults; --phi etc. override).
4. Baseline hold --hold s, then for each --freqs: RX start_circle (radius --radius ROM
   counts), settle, record --secs, stop, back to centre.
5. Clean up both boards (T: ! / stop / full ROI / 2048 / amp off; RX: open loop, 2048,
   amp off).

Scoring per frequency (M = T counts per RX count, from map_rx_to_t; columns rx, ry):
 - beam path at T = M @ (measured RX position - RX hold position)
 - "pos": sine fit at f of T's lock-in centre vs that beam path, per T axis: gain, lag.
   Only meaningful well below the lock-in update rate (~20-25 Hz): reported for f <= 5.
 - "power": median lock-in mean power / baseline locked power, against the "static"
   prediction (T frozen at the hold point, beam moving on the measured path through the
   fitted spot). Tracking that helps sits above static.

    python3 rx_pmw/track_circle.py --window 1515,2030,1835,2350 --freqs 1,2,5,10,20
"""
import argparse
import glob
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
from map_rx_to_t import RX, RX_PORT, RX_GAINS, OUT_LIMIT, fit, gauss  # noqa: E402

RES = os.path.join(os.path.dirname(HERE), "results")


def load_M():
    fs = sorted(glob.glob(os.path.join(RES, "map_rx_to_t_*.npz")))
    for f in reversed(fs):
        d = np.load(f, allow_pickle=True)
        if "M" in d:
            return d["M"], os.path.basename(f)
    raise RuntimeError("no map_rx_to_t result with M -- run map_rx_to_t.py first")


GN_DEFAULTS = ["gn_bias 0 0 0 0", "gn_bias_on 0", "gn_norm 0 0 50", "gn_ay 1", "gn_slide 0"]


def gn_apply(t, tcmds, log):
    """gn_* settings persist on T between runs: reset all to defaults, apply tcmds, verify.
    Returns False (and sends nothing) on firmware without gn_*."""
    def gn_seen(secs):
        end = time.time() + secs
        while time.time() < end:
            if any("gn: " in ln for ln in t.lines(0.1)):
                return True
        return False

    t.drain(0.3)                       # let earlier replies (lock-in setup) drain first
    t.send("gn_cfg")
    if not gn_seen(1.0):
        if any(c.startswith("gn_") for c in tcmds):
            raise RuntimeError("gn_* requested but T has no gn_cfg")
        return False
    for c in GN_DEFAULTS + list(tcmds):
        t.send(c)
        for ln in t.lines(0.15):
            if "ERR" in ln:
                raise RuntimeError("T rejected %r: %s" % (c, ln.strip()))
    check_gn(t, [c for c in tcmds if c.startswith("gn_")], log)
    return True


def check_gn(t, tcmds, log):
    """Read gn_cfg back and refuse to dither unless every requested gn_* value took."""
    want = dict(bias_on=0.0, c0A=0.0, kA=0.0, c0B=0.0, kB=0.0, norm_on=0.0, bg=0.0, floor=50.0,
                ay=1.0, slide=0.0)                      # firmware defaults = GN_DEFAULTS below
    for c in tcmds:
        w = c.split()
        v = [float(x) for x in w[1:]]
        if w[0] == "gn_bias_on":
            want["bias_on"] = float(v[0] != 0)
        elif w[0] == "gn_bias":
            want.update(c0A=v[0], kA=v[1], c0B=v[2], kB=v[3])
        elif w[0] == "gn_norm":
            want["norm_on"] = float(v[0] != 0)
            if len(v) > 1:
                want["bg"] = v[1]
            if len(v) > 2:
                want["floor"] = v[2]
        elif w[0] == "gn_ay":
            want["ay"] = v[0]
        elif w[0] == "gn_slide":
            want["slide"] = float(v[0] != 0)
    t.send("gn_cfg")
    got = None
    end = time.time() + 1.0
    while got is None and time.time() < end:
        for ln in t.lines(0.1):
            if "gn: " in ln:      # some FTA replies lack a newline, so gn: can be glued on
                got = dict(kv.split("=") for kv in ln[ln.index("gn: ") + 4:].split())
    if got is None:
        raise RuntimeError("no gn_cfg reply (firmware without gn_*?)")
    log("T gn_cfg: %s" % " ".join("%s=%s" % kv for kv in got.items()))
    for k, v in want.items():
        if abs(float(got[k]) - v) > 1e-6 + 1e-3 * abs(v):
            raise RuntimeError("gn %s is %s, wanted %g -- not dithering" % (k, got[k], v))


def sinefit(t, v, f):
    A = np.c_[np.sin(2 * np.pi * f * t), np.cos(2 * np.pi * f * t), np.ones_like(t), t - t.mean()]
    c = np.linalg.lstsq(A, v, rcond=None)[0]
    return complex(c[0], c[1])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--window", default="1515,2030,1835,2350")
    ap.add_argument("--step", type=int, default=15)
    ap.add_argument("--freqs", default="1,2,5,10,20")
    ap.add_argument("--radius", type=float, default=10, help="RX ROM counts")
    ap.add_argument("--secs", type=float, default=6)
    ap.add_argument("--ramp-in", type=float, default=1.0,
                    help="s to walk RX onto / off each circle (0 = step, the pre-12-17 behaviour)")
    ap.add_argument("--hold", type=float, default=4)
    ap.add_argument("--steps", type=float, default=0,
                    help="step test instead of circles: RX square steps of +-this many counts, "
                         "per axis (rx then ry), --step-reps times, --step-hold s per level")
    ap.add_argument("--step-reps", type=int, default=8)
    ap.add_argument("--step-hold", type=float, default=0.6)
    ap.add_argument("--approach", type=int, default=40)
    ap.add_argument("--fd", type=float, default=200)
    ap.add_argument("--a", type=int, default=20)
    ap.add_argument("--n", type=int, default=8)
    ap.add_argument("--phi", type=float, default=123)
    ap.add_argument("--beta", type=float, default=0.1)
    ap.add_argument("--kp", type=float, default=0.05)
    ap.add_argument("--ki", type=float, default=0.0)
    ap.add_argument("--kd", type=float, default=0.0)
    ap.add_argument("--kp-x", type=float, default=None, help="override kp on T x only")
    ap.add_argument("--kp-y", type=float, default=None, help="override kp on T y only")
    ap.add_argument("--max-delta", type=float, default=2)
    ap.add_argument("--grad-thresh", type=int, default=1)
    ap.add_argument("--label", default="")
    ap.add_argument("--tcmd", action="append", default=[],
                    help="raw T command sent after the lock-in setup, before dither_start (repeatable), "
                         "e.g. --tcmd 'gn_bias 4.65 -0.0087 0 0' --tcmd 'gn_bias_on 1'")
    ap.add_argument("--static", action="store_true",
                    help="lock, then park T at the lock centre (amp on, no dither) and read raw "
                         "photodiode power (adc_stream_start 1) through the circles")
    a = ap.parse_args()
    win = [int(v) for v in a.window.split(",")]
    freqs = [] if a.freqs.strip().lower() in ("", "none") else [float(v) for v in a.freqs.split(",")]
    M, mfile = load_M()
    t0 = time.time()
    events, dd, segs, adc = [], [], [], []           # segs: (label, f, t_start, t_end)

    def log(m):
        events.append((time.time(), m))
        print("[%6.2f] %s" % (time.time() - t0, m), flush=True)

    log("M from %s: %s" % (mfile, np.round(M, 3).tolist()))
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
        t.cmd("adc_stream_stop", 0.05)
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

    def pump_dd(secs, check=True):
        """Read T telemetry for secs; abort on RX railing."""
        for ln in t.lines(secs):
            if ln.startswith("dd,"):
                try:
                    dd.append([time.time()] + [float(v) for v in ln.split(",")[1:11]])
                except ValueError:
                    pass
            elif ln.startswith("a "):
                try:
                    adc.append((time.time(), float(ln[2:])))
                except ValueError:
                    pass
            if check and rx.rail:
                raise RuntimeError("RX railing")

    sc, spot = None, None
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
        # T scan first (RX idle, amp off)
        sc = grid_scan(t, win, a.step, log)
        spot, e, rr = fit(sc)
        bg = float(np.median(sc[:, 0]))
        log("spot P0 %.0f at (%.1f,%.1f) radii %.1f/%.1f th %.0f deg, res %.0f%%, bg %.0f"
            % (spot[0], spot[1], spot[2], abs(spot[3]), abs(spot[4]), np.degrees(spot[5]) % 180, 100 * rr, bg))
        if spot[0] < 200:
            raise RuntimeError("no beam in the window")
        # RX hold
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
        # rescan with RX powered and holding (its amp on can shift things), then lock
        sc = grid_scan(t, win, a.step, log)
        spot, e, rr = fit(sc)
        log("spot (RX holding) P0 %.0f at (%.1f,%.1f)" % (spot[0], spot[1], spot[2]))
        px, py = int(round(spot[1])), int(round(spot[2]))
        t.cmd("set_x 2048")
        t.cmd("set_y 2048")
        t.cmd("amp_enable", 0.05)
        ramp(t, 2048, 2048, px - a.approach, py + a.approach)
        ramp(t, px - a.approach, py + a.approach, px, py, step=10)
        lockin_setup(t, a)
        if a.kp_x is not None:
            t.cmd("set_kp_x %g" % a.kp_x, 0.02)
        if a.kp_y is not None:
            t.cmd("set_kp_y %g" % a.kp_y, 0.02)
        gn_apply(t, a.tcmd, log)
        t.cmd("set_x %d" % px, 0.01)
        t.cmd("set_y %d" % py, 0.01)
        t.send("dither_start")
        log("dither_start at (%d,%d), phi %g" % (px, py, a.phi))
        pump_dd(3.0)                      # let the lock settle before the baseline hold
        park = None
        if a.static:
            pump_dd(2.0)
            r = np.array(dd[-20:])
            park = (int(round(np.median(r[:, 4]))), int(round(np.median(r[:, 5]))))
            t.estop()
            t.cmd("stop", 0.1)
            t.cmd("amp_enable", 0.05)
            t.cmd("set_x %d" % park[0], 0.02)
            t.cmd("set_y %d" % park[1], 0.02)
            t.cmd("adc_stream_start 1", 0.1)
            log("STATIC: dither stopped, T parked at (%d,%d), raw PD streaming" % park)
        s0 = time.time()
        pump_dd(a.hold)
        segs.append(("hold", 0.0, s0, time.time()))
        def ramp_rx(y0, x0, y1, x1, secs):
            """Walk RX loop targets (ry, rx) in whole counts over secs, reading T meanwhile."""
            n = int(max(abs(y1 - y0), abs(x1 - x0)))
            for k in range(1, n + 1):
                rx.cmd("set_target_x %d" % round(y0 + (y1 - y0) * k / n), None, 0.0)
                rx.cmd("set_target_y %d" % round(x0 + (x1 - x0) * k / n), None, 0.0)
                pump_dd(secs / n)

        if a.steps:
            st_n = int(round(a.steps))
            for ax_name in ("rx", "ry"):
                for k in range(a.step_reps):
                    for sgn in (1, -1):
                        ty, tx_ = (cy, cx + sgn * st_n) if ax_name == "rx" else (cy + sgn * st_n, cx)
                        s0 = time.time()
                        rx.cmd("set_target_x %d" % ty, None, 0.0)
                        rx.cmd("set_target_y %d" % tx_, None, 0.0)
                        pump_dd(a.step_hold)
                        segs.append(("step_" + ax_name, float(sgn * st_n), s0, time.time()))
                rx.cmd("set_target_x %d" % cy, None, 0.0)
                rx.cmd("set_target_y %d" % cx, None, 0.0)
                pump_dd(1.0)
            freqs = []
        for f in freqs:
            # centred on the hold point; the cosine on loop 2 starts at cx + radius, so walk
            # there first (--ramp-in s) instead of stepping a whole radius at once
            if a.ramp_in > 0:
                ramp_rx(cy, cx, cy, cx + round(a.radius), a.ramp_in)
            rx.cmd("start_circle %d %d %d %d" % (round(f * 1000), round(a.radius * 10), cy, cx),
                   "OK", 1.0)
            pump_dd(max(1.0, 3.0 / f))
            s0 = time.time()
            pump_dd(max(a.secs, 6.0 / f))
            segs.append(("circle", f, s0, time.time()))
            rx.cmd("stop_sine", None, 0.3)
            last = rx.recent(0.2)
            if a.ramp_in > 0 and len(last):
                ramp_rx(int(round(last[-1, 1])), int(round(last[-1, 2])), cy, cx, a.ramp_in)
            rx.cmd("set_target_x %d" % cy, "OK")
            rx.cmd("set_target_y %d" % cx, "OK")
            pump_dd(1.0)
            r = np.array(dd[-20:])
            log("%g Hz done; T now (%.0f,%.0f) mean %.0f" % (f, r[-1, 4], r[-1, 5], np.median(r[:, 9])))
        s0 = time.time()
        pump_dd(a.hold)
        segs.append(("hold_end", 0.0, s0, time.time()))
    except RuntimeError as ex:
        log("ABORT: %s" % ex)
    finally:
        cleanup()
        rxrows = np.array(rx.rows).reshape(-1, 8)
        rx.close()

    D = np.array(dd).reshape(-1, len(DD_COLS))
    stamp = time.strftime("%Y%m%dT%H%M%S", time.localtime(t0))
    p = os.path.join(RES, "track_circle_%s%s.npz" % (stamp, ("_" + a.label) if a.label else ""))
    A_ = np.array(adc).reshape(-1, 2)
    np.savez(p, dd=D, dd_cols=DD_COLS, adc=A_, adc_cols=["host_t", "pd"], rx_tel=rxrows,
             rx_tel_cols=["host_t", "ry", "rx", "tgt_ry", "tgt_rx", "dac_y", "dac_x", "us"],
             segs=np.array(segs, dtype=object), M=M, spot=spot if spot is not None else [],
             scan=sc if sc is not None else [], rx_hold=[cy or 0, cx or 0],
             events=np.array(events, dtype=object), args=str(vars(a)))
    print("saved", p)
    if not segs or spot is None:
        return
    # ---- scoring
    ht, ry, rxx = rxrows[:, 0], rxrows[:, 1] - cy, rxrows[:, 2] - cx
    hold = [s for s in segs if s[0] == "hold"][0]
    if a.static:
        ka = (A_[:, 0] >= hold[2]) & (A_[:, 0] <= hold[3])
        P_base = np.mean(A_[ka, 1])
        x_hold, y_hold = park
        print("\nSTATIC baseline: T parked (%d,%d), raw PD mean %.0f, %.0f samples/s" % (
            x_hold, y_hold, P_base, ka.sum() / (hold[3] - hold[2])))
    else:
        k = (D[:, 0] >= hold[2]) & (D[:, 0] <= hold[3])
        P_base = np.median(D[k, 9])
        x_hold, y_hold = np.median(D[k, 4]), np.median(D[k, 5])
        print("\nbaseline: T lock (%.1f,%.1f), power %.0f, dd rate %.1f/s" % (
            x_hold, y_hold, P_base, k.sum() / (hold[3] - hold[2])))
    print(" f Hz | beam amp T x/y | pos gain/lag x | pos gain/lag y | power/base | static pred | T moved x/y rms")
    for lab, f, s0, s1 in segs:
        if lab != "circle":
            continue
        kr = (ht >= s0) & (ht <= s1)
        kd = (D[:, 0] >= s0) & (D[:, 0] <= s1)
        bx = M[0, 0] * rxx[kr] + M[0, 1] * ry[kr]          # beam offset at T, from RX measured
        by = M[1, 0] * rxx[kr] + M[1, 1] * ry[kr]
        tr, td = ht[kr] - s0, D[kd, 0] - s0
        Bx, By = sinefit(tr, bx, f), sinefit(tr, by, f)
        # static prediction: T frozen at the hold lock point; beam = spot centre + offset
        Ps = gauss((x_hold - bx, y_hold - by), 1.0, spot[1], spot[2], spot[3], spot[4], spot[5], 0.0)
        P0s = gauss((x_hold, y_hold), 1.0, spot[1], spot[2], spot[3], spot[4], spot[5], 0.0)
        static = float(np.mean(Ps) / P0s)
        if a.static:
            ka = (A_[:, 0] >= s0) & (A_[:, 0] <= s1)
            pw = float(np.mean(A_[ka, 1]) / P_base)
            mvx = mvy = 0.0
        else:
            pw = float(np.median(D[kd, 9]) / P_base)
            mvx, mvy = np.std(D[kd, 4]), np.std(D[kd, 5])
        if a.static:
            pos = "   (static: T parked)           "
        elif f <= 5:
            Tx, Ty = sinefit(td, D[kd, 4], f), sinefit(td, D[kd, 5], f)
            gx, gy = Tx / Bx, Ty / By
            pos = "%5.2f/%4.0f    | %5.2f/%4.0f   " % (abs(gx), -np.degrees(np.angle(gx)),
                                                     abs(gy), -np.degrees(np.angle(gy)))
        else:
            pos = "   (n/a: above lock-in rate)    "
        print("%5g | %5.1f / %5.1f  | %s | %6.2f    | %6.2f      | %4.1f / %4.1f"
              % (f, abs(Bx), abs(By), pos, pw, static, mvx, mvy))


if __name__ == "__main__":
    main()
