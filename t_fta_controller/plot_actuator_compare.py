#!/usr/bin/env python3
"""Actuator 1 (thin flexure, 12-10, fd 400) vs actuator 2 (stiffer, 12-17, fd 600): received
power vs RX circle frequency. Same physical circle (radius 10 ROM counts = 79 um) for both,
plus actuator 2 on radius 6, which gives about the same TX-parked power as actuator 1 at 10
(today's coupling spot is ~half as wide in RX counts).

Score = mean photodiode power over each circle segment (skipping its first 1 s) / that
run's scanned peak P0. Tracked runs use the lock-in cycle means (`dd` 'mean'); static runs
(T parked on the peak, amp on) use the raw ADC stream. Mean, not median: a static run's
median sits near background whenever the circle carries the spot off the fiber more than
half the time, which hides the power that does arrive.

    python3 t_fta_controller/plot_actuator_compare.py [--out results/actuator_compare_r10.png]
"""
import argparse, glob, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

RES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results")
INK, INK2, GRID = "#1a1a1a", "#5c5c5c", "#e6e6e6"
SETS = [("actuator 1 (thin), fd 400", "#257de0", "o", "track_circle_20261210T15*_n_bench400_r*.npz",
         "track_circle_20261210T15*_n_static_r*.npz"),
        ("actuator 2 (stiff), fd 600", "#f47230", "s", "track_circle_20261217T13*_r10_bench_r*.npz",
         "track_circle_20261217T1*_r10_*static*.npz"),
        ("actuator 2, radius 6 (matched)", "#00b894", "^", "track_circle_20261217T1*_r6_bench_r*.npz",
         "track_circle_20261217T1*_r6_bstatic_r*.npz")]


def score(path):
    d = np.load(path, allow_pickle=True); p0 = float(d["spot"][0]); out = {}
    static = "'static': True" in str(d["args"])
    if static:
        t, v = d["adc"][:, 0], d["adc"][:, 1]
    else:
        cols = list(d["dd_cols"]); t, v = d["dd"][:, 0], d["dd"][:, cols.index("mean")]
    for name, fr, t0, t1 in d["segs"]:
        if name != "circle": continue
        k = (t > float(t0) + 1) & (t < float(t1))
        if k.any(): out[float(fr)] = float(np.mean(v[k])) / p0
    return out


def collect(pattern):
    runs = [score(p) for p in sorted(glob.glob(os.path.join(RES, pattern)))]
    fs = sorted({f for r in runs for f in r})
    return fs, runs


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=os.path.join(RES, "actuator_compare_r10.png"))
    a = ap.parse_args()
    fig, axs = plt.subplots(1, 2, figsize=(12, 5.2))
    for ax in axs:
        for s_ in ("top", "right"): ax.spines[s_].set_visible(False)
        for s_ in ("left", "bottom"): ax.spines[s_].set_color(INK2)
        ax.tick_params(colors=INK2, labelsize=9); ax.grid(color=GRID, lw=0.8); ax.set_axisbelow(True)
        ax.set_xscale("log"); ax.set_xticks([1, 2, 3, 5, 10, 20]); ax.set_xticklabels(["1", "2", "3", "5", "10", "20"])
        ax.set_xlabel("RX circle frequency (Hz)", color=INK2, fontsize=10)
    table = []
    for label, color, mk, tp, sp in SETS:
        fs, tr = collect(tp); fss, st = collect(sp)
        tm = np.array([np.mean([r[f] for r in tr if f in r]) for f in fs])
        sm = np.array([np.mean([r[f] for r in st if f in r]) for f in fss])
        for r in tr:
            axs[0].plot(list(r), list(r.values()), ls="none", marker=mk, ms=4, color=color, alpha=0.45, zorder=3)
        axs[0].plot(fs, tm, color=color, lw=2, marker=mk, ms=7, mec="white", mew=1.5, zorder=4,
                    label="%s, tracking (n=%d)" % (label, len(tr)))
        axs[0].plot(fss, sm, color=color, lw=1.5, ls=(0, (4, 3)), zorder=3,
                    label="%s, TX parked (n=%d)" % (label, len(st)))
        common = [f for f in fs if f in fss]
        gain = [np.mean([r[f] for r in tr if f in r]) - sm[fss.index(f)] for f in common]
        axs[1].plot(common, gain, color=color, lw=2, marker=mk, ms=7, mec="white", mew=1.5, label=label, zorder=4)
        table.append((label, dict(zip(fs, tm)), dict(zip(fss, sm))))
    axs[0].set_ylabel("received power / scanned peak P0", color=INK2, fontsize=10); axs[0].set_ylim(0, 1.15)
    axs[0].set_title("Received power (radius 10 = 79 um unless noted)", color=INK, fontsize=12, loc="left")
    axs[0].legend(frameon=False, fontsize=8.5, labelcolor=INK, loc="upper right")
    axs[1].axhline(0, color="#9c9c9c", lw=1)
    axs[1].set_ylabel("tracking minus TX parked (fraction of P0)", color=INK2, fontsize=10)
    axs[1].set_title("Gain from tracking", color=INK, fontsize=12, loc="left")
    axs[1].legend(frameon=False, fontsize=9, labelcolor=INK, loc="upper right")
    fig.tight_layout(); fig.savefig(a.out, dpi=130); print("saved", a.out)
    for label, tm, sm in table:
        print(label); print("  tracked", {k: round(v, 2) for k, v in tm.items()}); print("  parked ", {k: round(v, 2) for k, v in sm.items()})


if __name__ == "__main__":
    main()
