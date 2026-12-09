#!/usr/bin/env python3
"""Plot one track_circle run: beam path at T (M x measured RX, about the lock point) vs T's
lock-in centre, per axis and per circle frequency, plus lock-in power / hold power, and an
x-y view per frequency.

    python3 rx_pmw/plot_tracking.py results/track_circle_<...>.npz [--cycles 3] [--out x.png]

Beam path: RX telemetry (~250 Hz) mapped through M, offset to the hold lock point.
T centre and power: the lock-in `dd` lines (20/s -- only 4 per cycle at 5 Hz).
Both are host-timestamped on arrival (similar USB latency on each board).
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

BEAM, TCOL = "#257de0", "#f47230"          # categorical slots 1, 2 (validated pair)
INK, INK2, GRID, REF = "#1a1a1a", "#5c5c5c", "#e6e6e6", "#9c9c9c"


def style(ax):
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(REF)
    ax.tick_params(colors=INK2, labelsize=8)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("npz")
    ap.add_argument("--cycles", type=float, default=3, help="cycles shown per frequency (min 1.5 s)")
    ap.add_argument("--from-start", action="store_true",
                    help="show the first cycles of each segment (default: the last = steady state)")
    ap.add_argument("--static", type=float, default=0.48,
                    help="measured T-parked power fraction to draw as a reference (12-09: 0.47-0.49)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    d = np.load(a.npz, allow_pickle=True)
    D, R, M = d["dd"], d["rx_tel"], d["M"]
    hy, hx = d["rx_hold"]
    segs = list(d["segs"])
    hold = [s for s in segs if s[0] == "hold"][0]
    kh = (D[:, 0] >= hold[2]) & (D[:, 0] <= hold[3])
    x0, y0, P_h = np.median(D[kh, 4]), np.median(D[kh, 5]), np.median(D[kh, 9])
    circ = [s for s in segs if s[0] == "circle"]
    args = d["args"].item() if d["args"].shape == () else str(d["args"])
    name = os.path.basename(a.npz).replace(".npz", "")

    fig = plt.figure(figsize=(13, 3.0 * len(circ) + 1.2), facecolor="white")
    gs = fig.add_gridspec(len(circ), 4, width_ratios=[3, 3, 3, 2.1], hspace=0.55, wspace=0.32)
    for i, (_, f, s0, s1) in enumerate(circ):
        span = max(a.cycles / f, 1.5)
        seg0 = s0
        if not a.from_start:
            s0 = s1 - span
        t1 = s0 + span
        kr = (R[:, 0] >= s0) & (R[:, 0] <= t1)
        kd = (D[:, 0] >= s0) & (D[:, 0] <= t1)
        rx, ry = R[kr, 2] - hx, R[kr, 1] - hy
        bx = x0 + M[0, 0] * rx + M[0, 1] * ry
        by = y0 + M[1, 0] * rx + M[1, 1] * ry
        tr, td = R[kr, 0] - s0, D[kd, 0] - s0
        # whole-segment power ratio for the panel title
        kall = (D[:, 0] >= seg0) & (D[:, 0] <= s1)
        pr = np.median(D[kall, 9]) / P_h
        for j, (lab, b, tc) in enumerate((("x", bx, D[kd, 4]), ("y", by, D[kd, 5]))):
            ax = fig.add_subplot(gs[i, j])
            style(ax)
            ax.plot(tr, b, color=BEAM, lw=2, label="beam (RX x M)")
            ax.plot(td, tc, color=TCOL, lw=2, marker="o", ms=4.5, mec="white", mew=1, label="T centre")
            ax.set_title("%g Hz  -  T %s   (mean T - beam %+.0f)" % (f, lab, np.mean(tc) - np.mean(b)),
                         loc="left", fontsize=10, color=INK)
            ax.set_ylabel("T DAC %s (counts)" % lab, fontsize=8, color=INK2)
            if i == len(circ) - 1:
                ax.set_xlabel("time (s)", fontsize=8, color=INK2)
            ax.axhline(np.mean(b), color=BEAM, lw=0.8, ls=":")
            ax.axhline(np.mean(tc), color=TCOL, lw=0.8, ls=":")
            if i == 0 and j == 0:
                fig.legend(*ax.get_legend_handles_labels(), frameon=False, fontsize=9,
                           loc="upper left", bbox_to_anchor=(0.01, 0.975), ncol=2)
            # direct labels at the right end
            ax.annotate("beam", (tr[-1], b[-1]), xytext=(4, 0), textcoords="offset points",
                        fontsize=8, color=INK2, va="center")
            ax.annotate("T", (td[-1], tc[-1]), xytext=(4, 0), textcoords="offset points",
                        fontsize=8, color=INK2, va="center")
            ax.set_xlim(0, span * 1.08)
        ax = fig.add_subplot(gs[i, 2])
        style(ax)
        ax.plot(td, D[kd, 9] / P_h, color=TCOL, lw=2, marker="o", ms=4.5, mec="white", mew=1)
        ax.axhline(1.0, color=REF, lw=1)
        ax.axhline(a.static, color=REF, lw=1, ls="--")
        ax.text(span * 1.07, 1.0, "locked", fontsize=7.5, color=INK2, ha="right", va="bottom")
        ax.text(span * 1.07, a.static, "T parked", fontsize=7.5, color=INK2, ha="right", va="bottom")
        ax.set_ylim(0, 1.15)
        ax.set_xlim(0, span * 1.08)
        ax.set_title("power / locked  (segment median %.2f)" % pr, loc="left", fontsize=10, color=INK)
        if i == len(circ) - 1:
            ax.set_xlabel("time (s)", fontsize=8, color=INK2)
        ax = fig.add_subplot(gs[i, 3])
        style(ax)
        ax.plot(bx, by, color=BEAM, lw=1.6)
        ax.plot(D[kd, 4], D[kd, 5], color=TCOL, lw=1.6, marker="o", ms=3.5, mec="white", mew=0.8)
        ax.plot([x0], [y0], marker="+", color=INK, ms=9, mew=1.5)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_title("x-y (+ = lock point)", loc="left", fontsize=10, color=INK)
        ax.set_xlabel("T x", fontsize=8, color=INK2)
        ax.set_ylabel("T y", fontsize=8, color=INK2)
    fig.suptitle("T tracking the RX circle - %s  (%s; dotted lines = means)" % (
        name, "steady state: last cycles of each segment" if not a.from_start else "segment start"),
        x=0.01, ha="left", fontsize=12, color=INK, y=0.995)
    fig.text(0.01, 0.005, "settings: %s" % args[:230], fontsize=6.5, color=INK2)
    out = a.out or a.npz.replace(".npz", "_tracking.png")
    fig.savefig(out, dpi=130, bbox_inches="tight")
    print(out)


if __name__ == "__main__":
    main()
