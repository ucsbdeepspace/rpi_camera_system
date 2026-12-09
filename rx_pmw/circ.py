#!/usr/bin/env python3
"""Both PMW3389 loops tracking a circle at once (ROM mode, 2D mount).

Same loops and gains as pmw_2d_test.py. `start_circle` (firmware 2026-11-11) drives
loop 1's target (sensor Y, via dac_y) as A*sin and loop 2's (sensor X, via dac_x) as
A*cos of one phase. The circle is centred A below the starting X reading so the
cosine starts without a step. For each frequency: each axis's tracking gain and lag
from fits against its own target, the rms radial and total path error, and a plot
of measured X-Y paths against the commanded circles, in um (7.9 um per ROM count).

    python tools/pmw_circle_test.py
"""
import argparse
import os
import re
import sys
import time

sys.path.insert(0, os.path.expanduser("~/sibling_repos/pmw3360_position_control/tools"))

import numpy as np  # noqa: E402
import serial  # noqa: E402
import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from pcap_sine_sweep import BAUD, send, reply  # noqa: E402

TEL = re.compile(r"\bx=(-?[\d.]+) y=(-?[\d.]+) tgt=(-?[\d.]+) tgt_y=(-?[\d.]+) "
                 r"dac_y=(\d+) dac_x=(\d+).*?\bus=(\d+)")
UM = 7.9


def fit(t, v, f):
    a = np.c_[np.sin(2 * np.pi * f * t), np.cos(2 * np.pi * f * t), np.ones_like(t), t]
    c = np.linalg.lstsq(a, v, rcond=None)[0]
    return complex(c[0], c[1]), c[2]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="COM20")
    ap.add_argument("--hz", type=int, default=3300)
    ap.add_argument("--centre", type=int, default=2150)
    ap.add_argument("--amp", type=float, default=10.0, help="radius, ROM counts")
    ap.add_argument("--freqs", default="1,2,5,10,15,20")
    ap.add_argument("--secs", type=float, default=3.0)
    ap.add_argument("--g1", default="2700,106284,17")
    ap.add_argument("--n1", default="15000,610")
    ap.add_argument("--g2", default="2047,45192,10")
    ap.add_argument("--n2", default="12300,360")
    ap.add_argument("--fc", type=int, default=900000)
    ap.add_argument("--out-limit", type=int, default=800)
    args = ap.parse_args()
    s = serial.Serial(args.port, BAUD, timeout=0.02)
    time.sleep(0.3)
    s.read(1 << 20)
    buf, rows, seg, live = [""], [], [-1], [False]

    def pump(sec):
        end = time.time() + sec
        while time.time() < end:
            buf[0] += s.read(65536).decode("ascii", "replace")
            lines = buf[0].split("\n")
            buf[0] = lines.pop()
            for ln in lines:
                m = TEL.search(ln)
                if m:
                    rows.append([float(v) for v in m.groups()] + [seg[0]])
                elif ln.startswith("ERR"):
                    print("   ", ln.strip())
            if live[0] and len(rows) > 150:
                r = np.array(rows[-150:])
                lim = args.out_limit - 5
                if (np.mean(np.abs(r[:, 4] - args.centre) >= lim) > 0.6
                        or np.mean(np.abs(r[:, 5] - args.centre) >= lim) > 0.6):
                    np.save("os.path.join(os.environ.get("PMW_OUT", "results"), "rail_dump.npy")", np.array(rows)); raise RuntimeError("RAILING: a DAC sat at its limit -- stopping")

    def cmd(c, expect="OK", w=2.0):
        send(s, c)
        if reply(s, expect, w) is None:
            print("no reply to", c)

    g1 = [int(v) for v in args.g1.split(",")]
    g2 = [int(v) for v in args.g2.split(",")]
    n1 = [int(v) for v in args.n1.split(",")]
    n2 = [int(v) for v in args.n2.split(",")]
    freqs = [float(v) for v in args.freqs.split(",")]
    try:
        for c in ("sensor_report 0", "sensor_start %d" % args.hz, "pmw_axis y -", "pmw_axis2 x",
                  "set_kp %d" % g1[0], "set_ki %d" % g1[1], "set_kd %d" % g1[2],
                  "set_kp2 %d" % g2[0], "set_ki2 %d" % g2[1], "set_kd2 %d" % g2[2],
                  "set_fc %d" % args.fc, "set_out_limit %d" % args.out_limit,
                  "set_notch %d %d" % tuple(n1), "set_notch2 %d %d" % tuple(n2), "lead_off",
                  "set_y %d" % args.centre, "set_x %d" % args.centre):
            cmd(c)
        cmd("amp_enable", "OK amp_enabled")
        send(s, "sensor_report %d" % max(1, args.hz // 250))
        pump(2.5)
        rows.clear()
        pump(0.6)
        a = np.array(rows)
        cy, cx = int(round(np.median(a[:, 0]))), int(round(np.median(a[:, 1])))
        cmd("set_axis2 1")
        cmd("set_target_x %d" % cy)
        cmd("set_mode closed_loop", "OK mode=closed_loop")
        live[0] = True
        pump(1.0)
        for k, f in enumerate(freqs):
            send(s, "start_circle %d %d %d %d" % (round(f * 1000), round(args.amp * 10), cy,
                                                   cx - round(args.amp)))
            pump(max(1.0, 3.0 / f))
            seg[0] = k
            pump(max(args.secs, 6.0 / f))
            seg[0] = -1
            send(s, "stop_sine")
            pump(0.3)
            # back to the starting point before the next circle
            cmd("set_target_x %d" % cy)
            pump(0.8)
    finally:
        for c in ("stop_sine", "set_mode open_loop", "set_axis2 0", "set_y 2048", "set_x 2048",
                  "amp_disable", "sensor_stop", "sensor_report 10"):
            send(s, c)
            time.sleep(0.1)
    a = np.array(rows)
    y1, x2, ty, tx, dy, dx, us, sg = a.T     # loop 1 reads sensor Y, loop 2 sensor X
    t = (np.unwrap(us, period=2 ** 32) - us[0]) / 1e6
    print("\n  Hz | Y: gain  lag | X: gain  lag | radius meas/cmd | rms radial  rms path (um)")
    out = []
    plt.rcParams.update({"font.size": 15, "font.family": "DejaVu Sans"})
    fig, axs = plt.subplots(2, int(np.ceil(len(freqs) / 2)), figsize=(17, 10))
    for ax, (k, f) in zip(axs.flat, enumerate(freqs)):
        m = sg == k
        if m.sum() < 30:
            continue
        (cyy, oy), (cty, oty) = fit(t[m], y1[m], f), fit(t[m], ty[m], f)
        (cxx, ox), (ctx, otx) = fit(t[m], x2[m], f), fit(t[m], tx[m], f)
        gy, gx = abs(cyy) / abs(cty), abs(cxx) / abs(ctx)
        ly = np.degrees(np.angle(cty) - np.angle(cyy)) % 360
        lx = np.degrees(np.angle(ctx) - np.angle(cxx)) % 360
        mx, my = x2[m] - otx, y1[m] - oty
        cmx, cmy = tx[m] - otx, ty[m] - oty
        rad = np.hypot(mx, my)
        rcmd = np.median(np.hypot(cmx, cmy))
        path = np.hypot(mx - cmx, my - cmy)
        print("%4g | %5.2f %4.0f° | %5.2f %4.0f° | %5.1f / %4.1f ct | %6.1f  %8.1f"
              % (f, gy, ly, gx, lx, np.median(rad), rcmd, (rad - rcmd).std() * UM,
                 np.sqrt(np.mean(path ** 2)) * UM))
        out.append((f, gy, ly, gx, lx, np.median(rad), rcmd))
        th = np.linspace(0, 2 * np.pi, 300)
        ax.plot(rcmd * np.cos(th) * UM, rcmd * np.sin(th) * UM, "--", color="#14202B", lw=2,
                label="commanded")
        ax.plot(mx * UM, my * UM, ".", color="#8A4FB0", ms=3, alpha=0.4, label="measured, every sample")
        ax.set_aspect("equal")
        lim = 1.6 * rcmd * UM
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_title("%g Hz · X %.2f/%.0f°, Y %.2f/%.0f°" % (f, gx, lx, gy, ly), fontsize=15, loc="left")
        ax.set_xlabel("sensor X (µm)")
        ax.set_ylabel("sensor Y (µm)")
        ax.grid(alpha=0.25)
    axs.flat[0].legend(frameon=False, fontsize=12, loc="lower left")
    fig.suptitle("PMW3389, smoothing off, both loops closed: tracking a %.0f µm-radius circle\n"
                 "titles: gain / lag per axis against its own target" % (args.amp * UM), fontsize=16)
    fig.tight_layout()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    base = os.path.join("results", "pmw_circle_%s" % stamp)
    fig.savefig(base + ".png", dpi=130)
    np.savez(base + ".npz", rows=a, cols=np.array(["y_loop1_sensorY", "x_loop2_sensorX", "tgt1", "tgt2",
                                                  "dac_y", "dac_x", "us", "segment"]),
             freqs=np.array(freqs), results=np.array(out), g1=args.g1, g2=args.g2, n1=args.n1,
             n2=args.n2, fc=args.fc, amp=args.amp, hz=args.hz, um_per_count=UM,
             note="circle: loop1 target A sin, loop2 target A cos; ROM counts")
    print("saved", base + ".npz", base + ".png")


if __name__ == "__main__":
    main()
