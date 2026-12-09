#!/usr/bin/env python3
"""
fta_pd_grid_scan.py -- fiber-coupling grid scan: step the T-side FTA over a
DAC grid and record the RX photodiode at each point.

Setup (2026-12-08): the RX fiber goes to a photodiode whose amp output is
wired to the T-side Nucleo's PA0 (A0, ADC1_IN5, via the FTVCA board's SMA
X1 -> HAT CNTRL_SIG). The T Nucleo runs camera_centroid_receiver with the
`read_pd [n]` command added 2026-12-08. The RX side is not driven at all.

Motion: open_loop `set_x`/`set_y` only. Every move is ramped in steps of at
most --ramp-step counts (grid_scan-style microstepping, no big jumps). Raster
order (every row scanned in the same +x direction, ramped return between
rows) so actuator hysteresis can't shear alternate rows of the map. Amp is
enabled only after both axes sit at 2048 (true zero output on the bipolar
amp; never leave an axis at 95 with the amp on). On exit -- normal, Ctrl-C,
SIGTERM or error -- ramps back to 2048,2048, amp_disable, then 95,95.

Usage:
    python3 fta_pd_grid_scan.py                       # coarse 1650-2450 step 100
    python3 fta_pd_grid_scan.py --center 2150,1950 --span 200 --step 20
    python3 fta_pd_grid_scan.py --single-step         # amp on at 2048, one 100-count step, off
    python3 fta_pd_grid_scan.py --dry-run             # read pd only, no motion
"""
import argparse
import os
import re
import signal
import sys
import time

import numpy as np
import serial

T_PORT = ("/dev/serial/by-id/"
          "usb-STMicroelectronics_STM32_STLink_066FFF515152827187153930-if01")
BAUD = 460800
DAC_MIN, DAC_MAX, DAC_ZERO = 95, 4000, 2048
ADC_FULL = 4095
RESULTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")

PD_RE = re.compile(r"OK pd_mean=([\d.]+) pd_min=(\d+) pd_max=(\d+) n=(\d+)")


class _Terminated(Exception):
    pass


def _on_sigterm(signum, frame):
    raise _Terminated()


class TLink:
    def __init__(self, port):
        self.s = serial.Serial(port, BAUD, timeout=0.005)
        time.sleep(0.2)
        self.s.reset_input_buffer()
        self.x = None
        self.y = None

    def cmd(self, line, expect="OK", timeout=0.5, retries=3):
        """Send a line, return the first OK/ERR reply (retries on silence or
        a mangled ERR, which this firmware's exact-match parser makes safe)."""
        for _ in range(retries):
            self.s.reset_input_buffer()
            self.s.write((line + "\n").encode())
            t0 = time.time()
            buf = b""
            while time.time() - t0 < timeout:
                buf += self.s.read(max(1, self.s.in_waiting))
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    l = raw.decode(errors="replace").strip()
                    if l.startswith(expect):
                        return l
                    if l.startswith("ERR"):
                        break
        raise RuntimeError(f"no {expect!r} reply to {line!r}")

    def status(self):
        self.s.reset_input_buffer()
        self.s.write(b"get_status\n")
        t0 = time.time()
        buf = b""
        while time.time() - t0 < 1.0:
            buf += self.s.read(max(1, self.s.in_waiting))
            for l in buf.decode(errors="replace").splitlines():
                if "amp=" in l and "dac_x=" in l:
                    return l
        return None

    def check_alive(self, last_uptime):
        """Abort if T reset (uptime went backwards) or the amp dropped out."""
        st = self.status()
        if st is None:
            raise RuntimeError("T stopped answering get_status")
        m = re.search(r"uptime=(\d+)s", st)
        up = int(m.group(1)) if m else None
        if up is not None and last_uptime is not None and up < last_uptime:
            raise RuntimeError(f"T Nucleo reset mid-scan (uptime {last_uptime}s -> {up}s)")
        if "amp=1" not in st:
            raise RuntimeError("amp dropped out mid-scan: " + st[:80])
        return up

    def set_axis(self, axis, v):
        v = int(min(max(v, DAC_MIN), DAC_MAX))
        r = self.cmd(f"set_{axis} {v}")
        if not r.startswith(f"OK {axis}="):
            raise RuntimeError(f"unexpected reply {r!r}")
        setattr(self, axis, v)

    def ramp_to(self, x, y, step, dwell):
        """Move one axis at a time, at most `step` counts per command."""
        for axis, tgt in (("x", x), ("y", y)):
            cur = getattr(self, axis)
            while cur != tgt:
                cur = tgt if abs(tgt - cur) <= step else cur + step * np.sign(tgt - cur)
                self.set_axis(axis, int(cur))
                time.sleep(dwell)

    def read_pd(self, n):
        r = self.cmd(f"read_pd {n}", expect="OK pd_mean", timeout=0.5 + n * 5e-5)
        m = PD_RE.search(r)
        return float(m.group(1)), int(m.group(2)), int(m.group(3))


def grid_axes(a):
    if a.center:
        cx, cy = (int(v) for v in a.center.split(","))
        half = a.span // 2
        x0, x1, y0, y1 = cx - half, cx + half, cy - half, cy + half
    else:
        x0, x1, y0, y1 = a.x0, a.x1, a.y0, a.y1
    x0, y0 = max(x0, DAC_MIN), max(y0, DAC_MIN)
    x1, y1 = min(x1, DAC_MAX), min(y1, DAC_MAX)
    return np.arange(x0, x1 + 1, a.step), np.arange(y0, y1 + 1, a.step)


def save_and_plot(xs, ys, pd, pmin, pmax, tag, meta):
    os.makedirs(RESULTS, exist_ok=True)
    stamp = time.strftime("%Y%m%dT%H%M%S")
    base = os.path.join(RESULTS, f"fta_pd_grid_scan_{tag}_{stamp}")
    np.savez(base + ".npz", dac_x=xs, dac_y=ys, pd_mean=pd, pd_min=pmin,
             pd_max=pmax, **meta)
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7, 6))
        dx = (xs[1] - xs[0]) if len(xs) > 1 else 1
        dy = (ys[1] - ys[0]) if len(ys) > 1 else 1
        im = ax.imshow(pd, origin="lower", aspect="auto", cmap="viridis",
                       extent=[xs[0] - dx / 2, xs[-1] + dx / 2,
                               ys[0] - dy / 2, ys[-1] + dy / 2])
        fig.colorbar(im, ax=ax, label="photodiode (ADC counts, 4095 = 3.3 V)")
        if np.isfinite(pd).any() and np.nanmax(pd) > 0:
            iy, ix = np.unravel_index(np.nanargmax(pd), pd.shape)
            ax.plot(xs[ix], ys[iy], "r+", ms=14, mew=2)
            ax.set_title(f"T-side grid scan, peak {pd[iy, ix]:.0f} at "
                         f"dac=({xs[ix]}, {ys[iy]})")
        else:
            ax.set_title("T-side grid scan (no signal)")
        ax.set_xlabel("T dac_x")
        ax.set_ylabel("T dac_y")
        fig.tight_layout()
        fig.savefig(base + ".png", dpi=120)
        plt.close(fig)
    except Exception as e:  # plotting is a convenience, data is already saved
        print(f"plot failed: {e}")
    return base


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=T_PORT)
    ap.add_argument("--x0", type=int, default=1650)
    ap.add_argument("--x1", type=int, default=2450)
    ap.add_argument("--y0", type=int, default=1650)
    ap.add_argument("--y1", type=int, default=2450)
    ap.add_argument("--center", help="X,Y centre for a fine scan (overrides x0..y1)")
    ap.add_argument("--span", type=int, default=600, help="fine-scan full width")
    ap.add_argument("--step", type=int, default=100)
    ap.add_argument("--ramp-step", type=int, default=20,
                    help="max counts per set_x/set_y while moving")
    ap.add_argument("--ramp-dwell", type=float, default=0.002)
    ap.add_argument("--settle", type=float, default=0.03,
                    help="wait at each grid point before reading (s)")
    ap.add_argument("--n-avg", type=int, default=16, help="ADC samples per point")
    ap.add_argument("--tag", default=None)
    ap.add_argument("--single-step", action="store_true",
                    help="amp on at 2048,2048, one ramped 100-count x step and back, amp off")
    ap.add_argument("--dry-run", action="store_true",
                    help="no motion: read the photodiode a few times and exit")
    a = ap.parse_args()

    xs, ys = grid_axes(a)
    tag = a.tag or ("fine" if a.center else "coarse")
    link = TLink(a.port)
    st = link.status()
    print("T status:", st[:110] if st else "NO STATUS")
    if st is None or "mode=open_loop" not in st:
        sys.exit("T Nucleo not answering / not in open_loop; aborting")

    if a.dry_run:
        for _ in range(5):
            print("pd mean/min/max:", link.read_pd(a.n_avg))
            time.sleep(0.2)
        print(f"grid would be {len(xs)} x {len(ys)} = {len(xs) * len(ys)} points: "
              f"x {xs[0]}..{xs[-1]}, y {ys[0]}..{ys[-1]}, step {a.step}")
        return

    pd = np.full((len(ys), len(xs)), np.nan)
    pmin = np.full_like(pd, np.nan)
    pmax = np.full_like(pd, np.nan)
    signal.signal(signal.SIGTERM, _on_sigterm)
    t_start = time.time()
    amp_on = False
    try:
        link.cmd("set_mode open_loop")
        link.set_axis("x", DAC_ZERO)
        link.set_axis("y", DAC_ZERO)
        link.cmd("amp_enable")
        amp_on = True
        time.sleep(1.0)
        uptime = link.check_alive(None)
        if a.single_step:
            print("pd at 2048,2048:", link.read_pd(a.n_avg))
            link.ramp_to(DAC_ZERO + 100, DAC_ZERO, a.ramp_step, a.ramp_dwell)
            time.sleep(0.5)
            print("pd at 2148,2048:", link.read_pd(a.n_avg))
            link.ramp_to(DAC_ZERO, DAC_ZERO, a.ramp_step, a.ramp_dwell)
            time.sleep(0.5)
            link.check_alive(uptime)
            print("single step done")
            return
        n_pts, k = len(xs) * len(ys), 0
        for iy, y in enumerate(ys):
            link.ramp_to(int(xs[0]), int(y), a.ramp_step, a.ramp_dwell)
            for ix, x in enumerate(xs):
                link.ramp_to(int(x), int(y), a.ramp_step, a.ramp_dwell)
                time.sleep(a.settle)
                pd[iy, ix], pmin[iy, ix], pmax[iy, ix] = link.read_pd(a.n_avg)
                k += 1
            uptime = link.check_alive(uptime)
            row = pd[iy]
            print(f"row {iy + 1:2d}/{len(ys)} y={y:4d}  pd max {np.nanmax(row):7.1f} "
                  f"at x={xs[int(np.nanargmax(row))]:4d}   ({k}/{n_pts}, "
                  f"{time.time() - t_start:.0f}s)", flush=True)
    except (KeyboardInterrupt, _Terminated):
        print("\ninterrupted -- returning to idle")
    except RuntimeError as e:
        print(f"\nABORT: {e} -- returning to idle")
    finally:
        try:
            if amp_on:
                link.ramp_to(DAC_ZERO, DAC_ZERO, a.ramp_step, a.ramp_dwell)
            link.cmd("amp_disable")
            link.set_axis("x", DAC_MIN)
            link.set_axis("y", DAC_MIN)
        except Exception as e:
            link.s.write(b"!")  # ISR-level estop: amp off immediately
            print(f"cleanup error ({e}); sent estop byte")
        st = link.status()
        print("final T status:", st[:110] if st else "NO STATUS")

    if a.single_step:
        return
    meta = dict(step=a.step, settle=a.settle, n_avg=a.n_avg,
                ramp_step=a.ramp_step, raster=True)
    base = save_and_plot(xs, ys, pd, pmin, pmax, tag, meta)
    print(f"saved {base}.npz / .png")
    if np.isfinite(pd).any():
        iy, ix = np.unravel_index(np.nanargmax(pd), pd.shape)
        print(f"peak pd {pd[iy, ix]:.1f} counts ({pd[iy, ix] / ADC_FULL * 3.3:.3f} V) "
              f"at dac_x={xs[ix]} dac_y={ys[iy]}; background median {np.nanmedian(pd):.1f}")
        if np.nanmax(pmax) >= ADC_FULL:
            print("WARNING: ADC hit full scale (4095) -- peak is clipped, "
                  "reduce photodiode gain/power")


if __name__ == "__main__":
    main()
