#!/usr/bin/env python3
"""Tracking power vs dither rate (2026-12-10 sweep, `track_circle_*_m_*` runs).

Each run: scan, lock, then RX circles at 1/2/5/10 Hz. Score = median lock-in cycle mean
(dd column 'mean', skipping the first 1 s of each segment) / that run's scanned peak P0.
Runs that lost the beam are drawn at their (near-zero) score with an x marker.

    python3 t_fta_controller/plot_dither_rate_sweep.py [--out results/dither_rate_sweep_20261210.png]
"""
import argparse
import glob
import os
import re

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

RES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results")
INK, INK2, GRID, REF = "#1a1a1a", "#5c5c5c", "#e6e6e6", "#9c9c9c"
SERIES = [("1 Hz", "#257de0", "o"), ("2 Hz", "#f47230", "s"), ("5 Hz", "#00b894", "^"),
          ("10 Hz", "#f2a600", "D")]


def score(path):
    d = np.load(path, allow_pickle=True)
    dd, cols = d["dd"], list(d["dd_cols"])
    t, m = dd[:, 0], dd[:, cols.index("mean")]
    p0 = float(d["spot"][0])
    out = {}
    for name, fr, t0, t1 in d["segs"]:
        k = (t > float(t0) + 1) & (t < float(t1))
        key = "hold" if name == "hold" else ("end" if name == "hold_end" else "%g Hz" % float(fr))
        out[key] = np.median(m[k]) / p0 if k.any() else np.nan
    fd = float(re.search(r"'fd': ([0-9.]+)", str(d["args"])).group(1))
    return fd, out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(RES, "dither_rate_sweep_20261210.png"))
    a = ap.parse_args()
    runs = [score(p) for p in sorted(glob.glob(os.path.join(RES, "track_circle_20261210T1*_m_*.npz")))]
    fds = sorted({fd for fd, _ in runs})
    lost = [fd for fd in fds if all(o.get("hold", 0) < 0.05 for f, o in runs if f == fd)]

    fig, ax = plt.subplots(figsize=(8.6, 5.6))
    for s_ in ("top", "right"):
        ax.spines[s_].set_visible(False)
    for s_ in ("left", "bottom"):
        ax.spines[s_].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    ax.axhline(0.48, color=REF, lw=1, ls=(0, (1, 2)))
    ax.text(1012, 0.48, "T parked\n(12-09)", color=INK2, fontsize=8.5, va="center")

    def mean_at(key):
        ys, allx, ally = [], [], []
        for fd in fds:
            v = [o[key] for f, o in runs if f == fd and key in o]
            allx += [fd] * len(v)
            ally += v
            ys.append(np.nan if fd in lost else np.mean(v))   # NaN breaks the line at lost rates
        return np.array(ys), np.array(allx), np.array(ally)

    xs = np.array(fds)
    ends = []
    hy, _, _ = mean_at("hold")
    ax.plot(xs, hy, color=REF, lw=1.5, ls=(0, (4, 3)), label="hold (locked, no circle)", zorder=2)
    ends.append([hy[~np.isnan(hy)][-1], "hold", INK2])
    for label, color, mk in SERIES:
        ys, allx, ally = mean_at(label)
        ax.plot(xs, ys, color=color, lw=2, marker=mk, ms=7, mec="white", mew=1.5, label=label,
                zorder=3)
        rep = np.array([np.sum(allx == x) > 1 for x in allx]) & ~np.isin(allx, lost)
        ax.plot(allx[rep], ally[rep], ls="none", marker=mk, ms=4, color=color, alpha=0.55, zorder=3)
        ends.append([ys[~np.isnan(ys)][-1], label, INK])
    # direct labels at the last working rate, nudged apart so none overlap
    ends.sort()
    for i in range(1, len(ends)):
        ends[i][0] = max(ends[i][0], ends[i - 1][0] + 0.045)
    xl = xs[~np.isin(xs, lost)][-1]
    for y, label, c in ends:
        ax.text(xl + 18, y, label, color=c, fontsize=9, va="center")
    ax.plot(lost, [0.02] * len(lost), ls="none", marker="x", ms=9, mew=2, color=INK, zorder=4)
    for fd in lost:
        ax.annotate("lost the\nbeam", (fd, 0.02), xytext=(0, 10), textcoords="offset points",
                    ha="center", color=INK, fontsize=8.5)

    ax.set_xlim(170, 1090)
    ax.set_ylim(0, 1.15)
    ax.set_xticks(fds)
    ax.set_xlabel("dither frequency fd (Hz)", color=INK, fontsize=10)
    ax.set_ylabel("lock-in power / scan peak P0", color=INK, fontsize=10)
    ax.set_title("T tracking an RX circle vs dither rate (actuator 1, 2026-12-10)", color=INK,
                 fontsize=11, loc="left", pad=28)
    ax.legend(loc="lower left", bbox_to_anchor=(0, 1.0), frameon=False, fontsize=9, ncol=5,
              handlelength=2.2, borderaxespad=0.2)
    fig.text(0.01, 0.015, "Circle: 79 um radius on RX. Dither amplitude a grows with fd (20 at 200 Hz to "
             "850 at 1000 Hz); phi and kp per rate from dither_phase.\n400 Hz line = mean of 2 runs "
             "(small markers = each run); other rates 1 run. 500 Hz: x barely moves; 1000 Hz: y "
             "barely moves.", color=INK2, fontsize=7.8, va="bottom")
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(a.out, dpi=130)
    print("saved", a.out)
    for fd, o in sorted(runs, key=lambda r: r[0]):
        print("%5.0f  " % fd + "  ".join("%s %.2f" % (k, v) for k, v in o.items()))


if __name__ == "__main__":
    main()
