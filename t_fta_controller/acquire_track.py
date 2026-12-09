#!/usr/bin/env python3
"""T side: find the beam, lock on with the dither/ascent lock-in, and re-find it if lost.

Runs against the FTA Controller firmware on T (7-element-array, see CLAUDE.md
2026-12-09). Sequence:

  1. ACQUIRE  firmware grid_scan over --window at --step (~2 s for 256 points; the
              firmware turns the amp on for the scan and off at the end). Background =
              scan median, peak = scan max. Refuses to continue if peak - background
              < --min-contrast (no beam in the window).
  2. APPROACH amp on with both DACs at 2048, ramp to a point --approach counts from the
              peak (always the same side, -x/+y: hysteresis is 20-40 counts), then step
              onto the peak.
  3. TRACK    dither_start with the lock-in parameters (defaults = the GUI's, phi
              overridable); log every `dd` telemetry line with host time.
  4. LOST?    if the lock-in mean power stays below the loss level (background +
              --loss-frac x contrast) for --loss-rows consecutive dd lines: stop the
              dither, then SPIRAL outward from the last centre using the ADC stream,
              and hand back to the dither as soon as the photodiode reads above the
              found level (background + --found-frac x contrast). If the spiral reaches
              --spiral-max without a hit, fall back to a full rescan.

On exit (end of --secs, Ctrl-C, SIGTERM, or any error): `!` byte, stop, ramp both
axes to 2048, amp_disable.

Saves results/acquire_track_<stamp>.npz: scan points, dd rows with host epoch time
(for alignment with RX telemetry), spiral samples, an event log, and the parameters.

    python3 t_fta_controller/acquire_track.py --window 1500,1800,2200,2500 --step 25 --secs 30
    python3 t_fta_controller/acquire_track.py --sim --secs 20 --sim-jump 8   # no hardware
"""
import argparse
import math
import os
import re
import signal
import sys
import time

import numpy as np

T_PORT = "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066FFF515152827187153930-if01"
BAUD = 460800
DD_COLS = ["host_t", "seq", "now_us", "dt_us", "xc", "yc", "s", "A", "B", "mean", "rms"]


# --------------------------------------------------------------------------- simulator
class SimT:
    """Minimal stand-in for the FTA Controller on T, enough to exercise this script.

    Beam: Gaussian, peak SIM_PEAK above background, 1/e^2 radius w, centred at (bx, by);
    `jump` moves it by (dx, dy) at a given time. Lock-in: dd lines at fd/N with the
    centre stepping up the true gradient (normalised step, like a converged loop)."""

    def __init__(self, bx=1860.0, by=2120.0, w=65.0, peak=1900.0, bg=25.0,
                 jump_t=None, jump=(120.0, -90.0), fd=200.0, n=8):
        self.bx, self.by, self.w, self.peak, self.bg = bx, by, w, peak, bg
        self.jump_t, self.jump, self.jumped = jump_t, jump, False
        self.t0 = time.time()
        self.x, self.y, self.amp = 2048, 2048, 0
        self.mode = "idle"
        self.out = ""
        self.step = 20
        self.rate = fd / n
        self.last_dd = time.time()
        self.seq = 0
        self.last_a = time.time()
        self.in_waiting = 0

    def P(self, x, y):
        if self.jump_t is not None and not self.jumped and time.time() - self.t0 > self.jump_t:
            self.bx += self.jump[0]
            self.by += self.jump[1]
            self.jumped = True
        r2 = (x - self.bx) ** 2 + (y - self.by) ** 2
        return self.bg + self.peak * math.exp(-2 * r2 / self.w ** 2) + np.random.normal(0, 3)

    def write(self, b):
        if b == b"!":
            self.mode = "idle"
            return
        for line in b.decode().strip().splitlines():
            self._cmd(line.strip())

    def _cmd(self, c):
        p = c.split()
        if not p:
            return
        k = p[0]
        if k == "set_grid_step_size":
            self.step = int(p[1])
        elif k in ("set_x", "set_y"):
            v = int(float(p[1]))
            setattr(self, k[-1], v)
            self.out += "%s_center set to %d\n" % (k[-1], v)
        elif k == "amp_enable":
            self.amp = 1
        elif k == "amp_disable":
            self.amp = 0
        elif k == "stop":
            self.mode = "idle"
            self.out += "stopped\n"
        elif k == "get_status":
            self.out += "status:0,%d,%d,%d,0,%d,0,0,0,0,0\n" % (self.x, self.y, self.amp,
                                                               int((time.time() - self.t0) * 1000))
        elif k == "grid_scan":
            x1, y1, x2, y2 = (int(v) for v in p[1:5])
            for x in range(x1, x2 + 1, self.step):
                for y in range(y2, y1 - 1, -self.step):
                    self.out += "SD %d %d %d\n" % (max(0, min(4095, round(self.P(x, y)))), x, y)
            self.out += "Grid scan complete\nscan_complete\n"
            self.amp = 0
        elif k == "adc_stream_start":
            self.mode = "stream"
            self.last_a = time.time()
            self.out += "adc_stream_started n_avg=1\n"
        elif k == "adc_stream_stop":
            self.mode = "idle"
        elif k == "dither_start":
            self.mode = "dither"
            self.amp = 1
            self.last_dd = time.time()
        else:
            self.out += "ok %s\n" % k

    def _tick(self):
        now = time.time()
        if self.mode == "stream":
            n = int((now - self.last_a) * 2200)
            if n:
                v = round(self.P(self.x, self.y))
                self.out += "".join("a %d\n" % v for _ in range(min(n, 200)))
                self.last_a = now
        elif self.mode == "dither":
            while now - self.last_dd >= 1 / self.rate:
                self.last_dd += 1 / self.rate
                m = self.P(self.x, self.y)
                gx = -4 * (self.x - self.bx) / self.w ** 2
                gy = -4 * (self.y - self.by) / self.w ** 2
                if m > self.bg + 0.02 * self.peak:          # no gradient in the background
                    self.x += 0.3 * gx * self.w ** 2 / 4    # 30 % of the way to the peak
                    self.y += 0.3 * gy * self.w ** 2 / 4    # per lock-in update
                self.seq += 1
                self.out += "dd,%d,%d,%d,%.1f,%.1f,0,0,0,%.1f,1.0\n" % (
                    self.seq, int(now * 1e6) % 2 ** 32, 40000, self.x, self.y, m)

    def read(self, n=1):
        self._tick()
        time.sleep(0.002)
        r, self.out = self.out[:max(n, 65536)], self.out[max(n, 65536):]
        return r.encode()

    def reset_input_buffer(self):
        self._tick()
        self.out = ""

    def close(self):
        pass


# --------------------------------------------------------------------------- link
class TLink:
    def __init__(self, s):
        self.s = s
        self.buf = ""

    def send(self, c):
        self.s.write((c + "\n").encode())

    def lines(self, secs):
        """Yield complete lines arriving over the next `secs` seconds."""
        end = time.time() + secs
        while True:
            self.buf += self.s.read(65536).decode("ascii", "replace")
            while "\n" in self.buf:
                ln, self.buf = self.buf.split("\n", 1)
                yield ln.strip()
            if time.time() >= end:
                return

    def drain(self, secs=0.05):
        return [ln for ln in self.lines(secs) if ln]

    def cmd(self, c, wait=0.03):
        self.send(c)
        return self.drain(wait)

    def status(self):
        self.send("get_status")
        for ln in self.lines(0.5):
            if ln.startswith("status:"):
                return [int(float(v)) for v in ln[7:].split(",")]
        return None

    def estop(self):
        self.s.write(b"!")
        time.sleep(0.05)


# --------------------------------------------------------------------------- steps
def ramp(link, x0, y0, x1, y1, step=20, dwell=0.003):
    n = int(max(abs(x1 - x0), abs(y1 - y0)) // step) + 1
    for i in range(1, n + 1):
        link.send("set_x %d" % round(x0 + (x1 - x0) * i / n))
        link.send("set_y %d" % round(y0 + (y1 - y0) * i / n))
        time.sleep(dwell)
    link.drain(0.02)


def grid_scan(link, win, step, log):
    x1, y1, x2, y2 = win
    link.cmd("set_grid_step_size %d" % step)
    link.cmd("set_x 2048")
    link.cmd("set_y 2048")
    link.send("grid_scan %d %d %d %d" % (x1, y1, x2, y2))
    pts, t0 = [], time.time()
    for ln in link.lines(120):
        m = re.match(r"SD (\d+) (\d+) (\d+)$", ln)
        if m:
            pts.append(tuple(int(v) for v in m.groups()))
        elif ln == "scan_complete":
            break
    # grid_scan also sets the ROI that set_x/set_y clamp to; restore the full range or a
    # later "ramp to 2048" stops at the window edge (it did: x parked at 1950, amp on)
    link.cmd("set_roi 95 95 4000 4000", 0.05)
    a = np.array(pts, dtype=float).reshape(-1, 3)
    log("scan %s step %d: %d points in %.1f s" % (win, step, len(a), time.time() - t0))
    return a


def spiral_points(cx, cy, pitch, arc, rmax):
    """Archimedean spiral from (cx, cy): radius grows `pitch` per turn, points ~`arc` apart."""
    pts, th = [(cx, cy)], 0.0
    while True:
        r = pitch * th / (2 * math.pi)
        if r > rmax:
            return pts
        th += arc / max(r, arc)
        r = pitch * th / (2 * math.pi)
        pts.append((cx + r * math.cos(th), cy + r * math.sin(th)))


def spiral(link, cx, cy, a, found, log, samples):
    """Amp is on. Walk the spiral with the ADC streaming; return (x, y) of the first point
    reading >= found, or None. Leaves the stream stopped."""
    lo, hi = 95, 4000
    pts = spiral_points(cx, cy, a.spiral_pitch, a.spiral_arc, a.spiral_max)
    link.cmd("adc_stream_start 1", 0.05)
    hit, n0 = None, len(samples)
    try:
        for x, y in pts:
            x, y = int(round(min(hi, max(lo, x)))), int(round(min(hi, max(lo, y))))
            link.send("set_x %d" % x)
            link.send("set_y %d" % y)
            vals = [int(ln[2:]) for ln in link.lines(a.spiral_dwell) if ln.startswith("a ")]
            v = float(np.median(vals[len(vals) // 2:])) if vals else float("nan")
            samples.append((time.time(), x, y, v))
            if v >= found:
                hit = (x, y)
                break
    finally:
        link.cmd("adc_stream_stop", 0.05)
        link.drain(0.05)
    log("spiral from (%d,%d): %d points, %s" % (cx, cy, len(samples) - n0,
        "HIT at (%d,%d)" % hit if hit else "no hit within %d" % a.spiral_max))
    return hit


def lockin_setup(link, a):
    mode = 4 if a.kd else (2 if a.ki else 1)
    for c in ("set_fd_ %g" % a.fd, "set_a %d" % a.a, "set_n %d" % a.n, "set_phi_deg %g" % a.phi,
              "set_dummy_toggle 0", "set_beta %.6f" % a.beta,
              "set_kp_x %g" % a.kp, "set_kp_y %g" % a.kp, "set_ki_x %g" % a.ki, "set_ki_y %g" % a.ki,
              "set_kd_x %g" % a.kd, "set_kd_y %g" % a.kd, "set_ctrl_u_limit %g" % a.max_delta,
              "set_control_update_mode %d" % mode, "set_ascent_thresh %d" % a.grad_thresh):
        link.cmd(c, 0.02)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=T_PORT)
    ap.add_argument("--window", default="1550,1800,2150,2400", help="x1,y1,x2,y2 T DAC")
    ap.add_argument("--step", type=int, default=25, help="scan step; keep below the spot (~65)")
    ap.add_argument("--min-contrast", type=float, default=100, help="peak - background needed")
    ap.add_argument("--approach", type=int, default=40)
    ap.add_argument("--secs", type=float, default=30, help="total tracking time")
    ap.add_argument("--loss-frac", type=float, default=0.15)
    ap.add_argument("--loss-rows", type=int, default=5, help="dd lines (~40 ms each at N=8)")
    ap.add_argument("--found-frac", type=float, default=0.3)
    ap.add_argument("--spiral-pitch", type=float, default=30)
    ap.add_argument("--spiral-arc", type=float, default=20)
    ap.add_argument("--spiral-max", type=float, default=300)
    ap.add_argument("--spiral-dwell", type=float, default=0.012)
    ap.add_argument("--max-reacq", type=int, default=5)
    # lock-in, GUI defaults except phi (12-08 measured lag ~-160 deg -> try 160)
    ap.add_argument("--fd", type=float, default=200)
    ap.add_argument("--a", type=int, default=20)
    ap.add_argument("--n", type=int, default=8)
    ap.add_argument("--phi", type=float, default=123)
    ap.add_argument("--beta", type=float, default=0.1)
    ap.add_argument("--kp", type=float, default=0.05)
    ap.add_argument("--ki", type=float, default=0.0)
    ap.add_argument("--kd", type=float, default=0.0)
    ap.add_argument("--max-delta", type=float, default=2)
    ap.add_argument("--grad-thresh", type=int, default=1)
    ap.add_argument("--out-dir", default=os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "results"))
    ap.add_argument("--sim", action="store_true", help="run against a simulated T")
    ap.add_argument("--sim-jump", type=float, default=None, help="sim: move the beam at t s")
    a = ap.parse_args()
    win = [int(v) for v in a.window.split(",")]

    if a.sim:
        s = SimT(jump_t=a.sim_jump)
    else:
        import serial
        s = serial.Serial(a.port, BAUD, timeout=0.005)
        time.sleep(0.3)
    s.reset_input_buffer()
    link = TLink(s)

    t_start = time.time()
    events, dd, spiral_log = [], [], []
    scans = []

    def log(msg):
        events.append((time.time(), msg))
        print("[%6.2f] %s" % (time.time() - t_start, msg), flush=True)

    state = {"x": 2048, "y": 2048, "clean": False, "saved": False}

    def cleanup(*_):
        if state["clean"]:
            return
        state["clean"] = True
        try:
            link.estop()
            link.cmd("stop", 0.1)
            link.cmd("adc_stream_stop", 0.05)
            st = link.status()
            x0, y0 = (st[1], st[2]) if st else (state["x"], state["y"])
            ramp(link, x0, y0, 2048, 2048)
            link.cmd("amp_disable", 0.1)
            log("cleanup: %s" % link.status())
        except Exception as e:                       # last resort: estop byte again
            link.estop()
            log("cleanup error %r" % e)

    def on_signal(*_):
        log("signal: stopping")
        cleanup()
        save()
        sys.exit(1)

    def save():
        if state["saved"]:
            return
        state["saved"] = True
        os.makedirs(a.out_dir, exist_ok=True)
        p = os.path.join(a.out_dir, "acquire_track_%s%s.npz" % (
            "sim_" if a.sim else "", time.strftime("%Y%m%dT%H%M%S", time.localtime(t_start))))
        np.savez(p, dd=np.array(dd, dtype=float).reshape(-1, len(DD_COLS)), dd_cols=DD_COLS,
                 scans=(np.vstack([np.c_[np.full(len(sc), i), sc] for i, sc in enumerate(scans)])
                        if scans else np.zeros((0, 4))),
                 scan_cols=["scan_i", "adc", "x", "y"],
                 spiral=np.array(spiral_log, dtype=float).reshape(-1, 4),
                 spiral_cols=["host_t", "x", "y", "adc"],
                 events=np.array(events, dtype=object), args=str(vars(a)))
        print("saved", p)

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    try:
        st = link.status()
        log("T status %s" % st)
        if st is None:
            raise RuntimeError("no status from T")
        if st[3]:
            raise RuntimeError("T amp is already on -- refusing to start")
        sc = grid_scan(link, win, a.step, log)
        scans.append(sc)
        if not len(sc):
            raise RuntimeError("scan returned no points")
        bg, i = float(np.median(sc[:, 0])), int(sc[:, 0].argmax())
        peak, px, py = sc[i]
        contrast = peak - bg
        log("background %.0f, peak %.0f at (%d,%d), contrast %.0f, saturated %d"
            % (bg, peak, px, py, contrast, int((sc[:, 0] >= 4095).sum())))
        if contrast < a.min_contrast:
            raise RuntimeError("no beam in the window (contrast %.0f < %.0f)" % (contrast, a.min_contrast))
        loss, found = bg + a.loss_frac * contrast, bg + a.found_frac * contrast
        log("loss level %.0f, found level %.0f" % (loss, found))

        # approach: amp on at 2048, ramp to the approach point, then onto the peak
        link.cmd("set_x 2048")
        link.cmd("set_y 2048")
        link.cmd("amp_enable", 0.05)
        ax_, ay_ = int(px) - a.approach, int(py) + a.approach
        ramp(link, 2048, 2048, ax_, ay_)
        ramp(link, ax_, ay_, int(px), int(py), step=10)
        state["x"], state["y"] = int(px), int(py)
        time.sleep(0.05)

        lockin_setup(link, a)
        reacq = 0
        end = time.time() + a.secs
        while time.time() < end:
            link.cmd("set_x %d" % state["x"], 0.01)
            link.cmd("set_y %d" % state["y"], 0.01)
            link.send("dither_start")
            log("dither_start at (%d,%d)" % (state["x"], state["y"]))
            low = 0
            lost = False
            for ln in link.lines(max(0.0, end - time.time())):
                if not ln.startswith("dd,"):
                    continue
                p = ln.split(",")
                try:
                    row = [time.time()] + [float(v) for v in p[1:11]]
                except ValueError:
                    continue
                dd.append(row)
                state["x"], state["y"] = int(round(row[4])), int(round(row[5]))
                low = low + 1 if row[9] < loss else 0
                if low >= a.loss_rows:
                    lost = True
                    break
            if not lost:
                break
            link.estop()
            link.cmd("stop", 0.05)
            log("LOST at (%d,%d): mean < %.0f for %d dd lines" % (state["x"], state["y"], loss, low))
            reacq += 1
            if reacq > a.max_reacq:
                log("giving up after %d reacquisitions" % a.max_reacq)
                break
            link.cmd("amp_enable", 0.02)              # stop leaves the amp on; be explicit
            hit = spiral(link, state["x"], state["y"], a, found, log, spiral_log)
            if hit is None:
                link.cmd("set_x %d" % state["x"])
                link.cmd("set_y %d" % state["y"])
                ramp(link, state["x"], state["y"], 2048, 2048)
                link.cmd("amp_disable", 0.05)
                sc = grid_scan(link, win, a.step, log)
                scans.append(sc)
                j = int(sc[:, 0].argmax())
                if sc[j, 0] - bg < a.min_contrast:
                    log("rescan found no beam -- stopping")
                    break
                hx, hy = int(sc[j, 1]), int(sc[j, 2])
                log("rescan peak %.0f at (%d,%d)" % (sc[j, 0], hx, hy))
                link.cmd("amp_enable", 0.05)
                ramp(link, 2048, 2048, hx - a.approach, hy + a.approach)
                ramp(link, hx - a.approach, hy + a.approach, hx, hy, step=10)
                hit = (hx, hy)
            state["x"], state["y"] = hit
        log("tracking done: %d dd lines, %d reacquisitions" % (len(dd), reacq))
    except RuntimeError as e:
        log("ABORT: %s" % e)
    finally:
        cleanup()
        save()
    if dd:
        r = np.array(dd)
        print("xc %.0f..%.0f  yc %.0f..%.0f  mean power median %.0f"
              % (r[:, 4].min(), r[:, 4].max(), r[:, 5].min(), r[:, 5].max(), np.median(r[:, 9])))


if __name__ == "__main__":
    main()
