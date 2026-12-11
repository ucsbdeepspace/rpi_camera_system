#!/usr/bin/env python3
"""Map RX fiber motion to T coupling-peak motion: hold RX at offsets (closed loop on its
PMW3389), T grid-scan + Gaussian fit at each, solve the 2x2 matrix T counts / RX count.

RX: ROM mode, 0x0D = 00 (checked first), the 12-09 gains (CLAUDE.md). Loop 1 holds
sensor Y as read with `pmw_axis y -` ("ry"), loop 2 raw sensor X ("rx"); both in ROM
counts (~7.9 um). A background thread logs every RX telemetry line and trips a stop if a
DAC sits at its limit.

T: FTA Controller grid_scan over --window (amp on only during each scan; the firmware
turns it off at the end), full ROI restored after each, rotated elliptical Gaussian fit.

Order: C, +rx, C, -rx, C, +ry, C, -ry, C. Each offset's shift is taken against the mean
of the two centre scans either side, which cancels slow drift (T's lock crept ~13
counts in 20 s on 12-09).

    python3 rx_pmw/map_rx_to_t.py --window 1515,2030,1835,2350 --step 15 --offset 10
"""
import argparse
import os
import re
import signal
import sys
import threading
import time

import numpy as np
import serial
from scipy.optimize import curve_fit

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "t_fta_controller"))
from acquire_track import TLink, T_PORT, BAUD, grid_scan  # noqa: E402

RX_PORT = "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066AFF343433464757215042-if01"
TEL = re.compile(r"\bx=(-?[\d.]+) y=(-?[\d.]+) tgt=(-?[\d.]+) tgt_y=(-?[\d.]+) "
                 r"dac_y=(\d+) dac_x=(\d+).*?\bus=(\d+)")
RX_GAINS = ["set_kp 1773", "set_ki 328724", "set_kd 33", "set_kp2 1876", "set_ki2 183032",
            "set_kd2 17", "set_fc 405000", "set_notch 117300 1610", "set_notch2 13600 890",
            "lead_off"]
OUT_LIMIT = 800


def gauss(XY, P0, x0, y0, wa, wb, th, bg):
    X, Y = XY
    dx, dy = X - x0, Y - y0
    c, s = np.cos(th), np.sin(th)
    u, w = c * dx + s * dy, -s * dx + c * dy
    return bg + P0 * np.exp(-2 * u ** 2 / wa ** 2 - 2 * w ** 2 / wb ** 2)


def fit(sc):
    v, x, y = sc[:, 0], sc[:, 1], sc[:, 2]
    i = v.argmax()
    # starting radii from the half-max extent (FWHM ~ 1.18 x the 1/e^2 radius), so the fit
    # works for both the 12-09 actuator's ~65-count spot and the stiffer one's ~700-1300
    k = v > 25 + 0.5 * (v.max() - 25)
    wa = max(20.0, (x[k].max() - x[k].min()) / 1.18) if k.sum() > 2 else 50
    wb = max(20.0, (y[k].max() - y[k].min()) / 1.18) if k.sum() > 2 else 40
    p, cov = curve_fit(gauss, (x, y), v, p0=[v.max() - 25, x[i], y[i], wa, wb, 0.0, 25], maxfev=20000)
    e = np.sqrt(np.diag(cov))
    res = v - gauss((x, y), *p)
    return p, e, res.std() / max(p[0], 1)


class RX:
    def __init__(self, port):
        self.s = serial.Serial(port, 460800, timeout=0.02)
        time.sleep(0.3)
        self.s.reset_input_buffer()
        self.rows, self.replies, self.buf = [], [], ""
        self.rail = None
        self.run = True
        self.watch = False
        self.lock = threading.Lock()
        self.th = threading.Thread(target=self._reader, daemon=True)
        self.th.start()

    def _reader(self):
        while self.run:
            self.buf += self.s.read(65536).decode("ascii", "replace")
            lines = self.buf.split("\n")
            self.buf = lines.pop()
            for ln in lines:
                m = TEL.search(ln)
                if m:
                    r = [time.time()] + [float(v) for v in m.groups()]
                    with self.lock:
                        self.rows.append(r)
                    if self.watch and (abs(r[5] - 2048) >= OUT_LIMIT - 5 or abs(r[6] - 2048) >= OUT_LIMIT - 5):
                        self.rail = r
                elif ln.strip():
                    with self.lock:
                        self.replies.append(ln.strip())

    def cmd(self, c, expect=None, wait=1.0):
        with self.lock:
            self.replies.clear()
        self.s.write((c + "\n").encode())
        end = time.time() + wait
        while time.time() < end:
            with self.lock:
                hit = [r for r in self.replies if expect is None or expect in r]
            if hit:
                return hit[0]
            time.sleep(0.01)
        return None

    def recent(self, secs):
        t = time.time() - secs
        with self.lock:
            return np.array([r for r in self.rows if r[0] >= t]).reshape(-1, 8)

    def close(self):
        self.run = False
        self.th.join(1)
        self.s.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--window", default="1515,2030,1835,2350")
    ap.add_argument("--step", type=int, default=15)
    ap.add_argument("--offset", type=int, default=10, help="RX ROM counts")
    ap.add_argument("--settle", type=float, default=0.6)
    ap.add_argument("--out-dir", default=os.path.join(os.path.dirname(HERE), "results"))
    a = ap.parse_args()
    win = [int(v) for v in a.window.split(",")]
    t0 = time.time()
    events = []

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
        t.cmd("set_roi 95 95 4000 4000", 0.05)
        t.cmd("set_x 2048")
        t.cmd("set_y 2048")
        t.cmd("amp_disable", 0.1)
        rx.watch = False
        for c in ("stop_sine", "set_mode open_loop", "set_axis2 0", "set_y 2048", "set_x 2048",
                  "amp_disable", "sensor_stop", "sensor_report 10"):
            rx.cmd(c, wait=0.15)
        log("cleanup: T %s | RX %s" % (t.status(), rx.cmd("get_status", "STATUS", 1.0) and "ok"))

    def on_sig(*_):
        log("signal -- stopping")
        cleanup()
        sys.exit(1)

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    scans, fits, plan, rxpos = [], [], [], []
    try:
        st = t.status()
        log("T %s" % st)
        if st is None or st[3]:
            raise RuntimeError("T not idle (amp on or no reply)")
        for reg, want in (("2a", "0x00"), ("0d", "0x00")):
            r = rx.cmd("pmw_reg " + reg, "pmw_reg", 1.0) or ""
            if want not in r:
                raise RuntimeError("RX sensor not as expected: %s" % r)
        for c in ["sensor_report 0", "sensor_start 3300", "pmw_axis y -", "pmw_axis2 x"] + RX_GAINS + [
                "set_out_limit %d" % OUT_LIMIT, "set_y 2048", "set_x 2048"]:
            if rx.cmd(c, "OK", 1.0) is None:
                raise RuntimeError("RX no OK to %s" % c)
        rx.cmd("amp_enable", "OK amp_enabled", 1.0)
        rx.cmd("sensor_report 13")
        time.sleep(2.0)
        b = rx.recent(0.6)
        if len(b) < 50:
            raise RuntimeError("RX telemetry missing")
        cy, cx = int(round(np.median(b[:, 1]))), int(round(np.median(b[:, 2])))
        rx.cmd("set_axis2 1", "OK")
        rx.cmd("set_target_x %d" % cy, "OK")
        if rx.cmd("set_mode closed_loop", "mode=closed_loop", 1.5) is None:
            raise RuntimeError("RX did not engage closed loop")
        rx.watch = True
        log("RX holding ry=%d rx=%d" % (cy, cx))
        time.sleep(1.0)

        o = a.offset
        seq = [(0, 0), (o, 0), (0, 0), (-o, 0), (0, 0), (0, o), (0, 0), (0, -o), (0, 0)]
        for k, (drx, dry) in enumerate(seq):
            rx.cmd("set_target_x %d" % (cy + dry), "OK")
            rx.cmd("set_target_y %d" % (cx + drx), "OK")
            time.sleep(a.settle)
            if rx.rail:
                raise RuntimeError("RX railing")
            pre = rx.recent(0.3)
            sc = grid_scan(t, win, a.step, log)
            post = rx.recent(3.0)
            if rx.rail:
                raise RuntimeError("RX railing")
            p, e, rr = fit(sc)
            meas = (np.mean(post[:, 2]) - cx, np.mean(post[:, 1]) - cy)     # (rx, ry) actual
            scans.append(np.c_[np.full(len(sc), k), sc])
            fits.append(list(p) + list(e[:3]) + [rr])
            plan.append((drx, dry))
            rxpos.append((meas[0], meas[1], np.std(post[:, 2]), np.std(post[:, 1])))
            log("RX cmd (%+d,%+d) meas (%+.2f,%+.2f) sd (%.2f,%.2f) | T peak %.0f at (%.1f,%.1f) +-(%.1f,%.1f) res %.0f%%"
                % (drx, dry, meas[0], meas[1], rxpos[-1][2], rxpos[-1][3], p[0], p[1], p[2], e[1], e[2], 100 * rr))
    except RuntimeError as ex:
        log("ABORT: %s" % ex)
    finally:
        cleanup()
        rows = np.array(rx.rows).reshape(-1, 8)
        rx.close()

    F = np.array(fits)
    stamp = time.strftime("%Y%m%dT%H%M%S", time.localtime(t0))
    os.makedirs(a.out_dir, exist_ok=True)
    p = os.path.join(a.out_dir, "map_rx_to_t_%s.npz" % stamp)
    np.savez(p, scans=np.vstack(scans) if scans else np.zeros((0, 4)),
             fits=F, fit_cols=["P0", "x0", "y0", "wa", "wb", "th", "bg", "ex0", "ey0", "ex1", "res_frac"],
             plan=np.array(plan), rx_meas=np.array(rxpos), rx_tel=rows,
             rx_tel_cols=["host_t", "ry", "rx", "tgt_ry", "tgt_rx", "dac_y", "dac_x", "us"],
             events=np.array(events, dtype=object), args=str(vars(a)))
    print("saved", p)
    if len(F) == 9:
        def shift(i):
            c = (F[i - 1, 1:3] + F[i + 1, 1:3]) / 2
            return F[i, 1:3] - c
        R = np.array(rxpos)
        drx = (R[1, :2] - R[3, :2])          # actual RX motion between +rx and -rx holds
        dry = (R[5, :2] - R[7, :2])
        dT_rx = shift(1) - shift(3)
        dT_ry = shift(5) - shift(7)
        A = np.c_[drx, dry]                   # columns: RX displacement (rx, ry) per test
        B = np.c_[dT_rx, dT_ry]               # columns: T peak displacement (x, y)
        M = B @ np.linalg.inv(A)
        cen = F[[0, 2, 4, 6, 8], 1:3]
        print("centre-scan drift (T x,y): ", " ".join("(%.1f,%.1f)" % tuple(c) for c in cen))
        print("RX +-%d on rx -> T moves (%.1f, %.1f); on ry -> (%.1f, %.1f)" % (o, *dT_rx, *dT_ry))
        print("M (T counts per RX ROM count), columns rx, ry:\n", np.round(M, 3))
        r = 10
        th = np.linspace(0, 2 * np.pi, 9)[:-1]
        pts = M @ np.vstack([r * np.cos(th), r * np.sin(th)])
        print("a 10-count RX circle maps to a T ellipse with semi-axes %.1f / %.1f counts"
              % tuple(np.linalg.svd(M * r, compute_uv=False)))
        np.savez(p, **dict(np.load(p, allow_pickle=True)), M=M)


if __name__ == "__main__":
    main()
