#!/usr/bin/env python3
"""Deck figures for 2026-12-17: (1) the coupling spot before / after the fiber loop
(heatmaps + y profile through the peak); (2) where TX's lock settles in y after each RX
step, before and after the loop, against where it should go.

    python3 t_fta_controller/plot_spot_steps.py
"""
import glob, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

RES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results")
INK, INK2, GRID, REF = "#1a1a1a", "#5c5c5c", "#e6e6e6", "#9c9c9c"
C1, C2 = "#257de0", "#f47230"


def style(ax):
    for s in ("top", "right"): ax.spines[s].set_visible(False)
    for s in ("left", "bottom"): ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=9)


def grid(path):
    sc = np.load(path)["scan"]; v, x, y = sc[:, 0], sc[:, 1], sc[:, 2]
    xs, ys = np.unique(x), np.unique(y); Z = np.full((len(ys), len(xs)), np.nan)
    Z[np.searchsorted(ys, y), np.searchsorted(xs, x)] = v
    return xs, ys, Z


def spot_fig():
    runs = [("before the loop", os.path.join(RES, "pd_grid_scan_20261217T125601.npz"), C1),
            ("after the loop", os.path.join(RES, "pd_grid_scan_20261217T161650.npz"), C2)]
    fig = plt.figure(figsize=(13, 4.6)); gs = fig.add_gridspec(1, 3, width_ratios=[1, 1, 1.25])
    pax = fig.add_subplot(gs[2]); style(pax); pax.grid(color=GRID, lw=0.8); pax.set_axisbelow(True)
    for i, (lab, p, col) in enumerate(runs):
        xs, ys, Z = grid(p); bg = np.nanmedian(Z[:3]); j = np.unravel_index(np.nanargmax(Z), Z.shape)
        ax = fig.add_subplot(gs[i]); style(ax)
        x0, y0 = xs[j[1]], ys[j[0]]
        ax.imshow(Z, origin="lower", extent=[xs[0], xs[-1], ys[0], ys[-1]], aspect="auto", cmap="viridis")
        ax.set_xlim(x0 - 900, x0 + 900); ax.set_ylim(y0 - 1400, y0 + 1400)
        ax.axvline(x0, color="white", lw=0.8, ls=(0, (3, 3)))
        ax.set_title("%s (peak %.0f)" % (lab, np.nanmax(Z)), color=INK, fontsize=11, loc="left")
        ax.set_xlabel("TX x (DAC counts)", color=INK2); ax.set_ylabel("TX y (DAC counts)", color=INK2)
        k = np.abs(xs - x0) <= 50; prof = np.nanmean(Z[:, k], axis=1)
        pax.plot(ys - y0, (prof - bg) / (np.nanmax(prof) - bg), color=col, lw=2, label=lab)
    pax.set_xlim(-1400, 1400); pax.set_ylim(-0.05, 1.08)
    pax.set_xlabel("TX y from the peak (DAC counts)", color=INK2)
    pax.set_ylabel("PD power, normalised", color=INK2)
    pax.set_title("y profile through the peak", color=INK, fontsize=11, loc="left")
    pax.legend(frameon=False, fontsize=9, labelcolor=INK)
    fig.suptitle("Coupling spot (photodiode vs TX position): two lobes in y; a fiber loop merges them "
                 "into one flat top", color=INK, fontsize=12, x=0.01, ha="left")
    fig.tight_layout(); out = os.path.join(RES, "spot_before_after_loop_20261217.png"); fig.savefig(out, dpi=130)
    print("saved", out)


def settles(path):
    d = np.load(path, allow_pickle=True); dd, M = d["dd"], np.asarray(d["M"], float); out = []
    for s in d["segs"]:
        if s[0] != "step_rx": continue
        t1 = float(s[3]); k = (dd[:, 0] > t1 - 0.2) & (dd[:, 0] < t1)
        if k.any(): out.append((float(s[1]), np.median(dd[k, 5]), np.median(dd[k, 9])))
    return np.array(out), M


def steps_fig():
    runs = [("before the loop (beta 0.1)", sorted(glob.glob(os.path.join(RES, "track_circle_*_steps_b0.1.npz")))[-1], C1),
            ("after the loop", sorted(glob.glob(os.path.join(RES, "track_circle_*_steps_loop.npz")))[-1], C2)]
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.6), sharey=True)
    for ax, (lab, p, col) in zip(axs, runs):
        style(ax); ax.grid(axis="y", color=GRID, lw=0.8); ax.set_axisbelow(True)
        S, M = settles(p); ok = S[:, 2] > 300
        shift = M[1, 0] * 2                                   # T y per +2 RX counts (rx column)
        for lvl, xpos in ((2, 0), (-2, 1)):
            k = (S[:, 0] == lvl) & ok
            jit = np.linspace(-0.12, 0.12, k.sum()) if k.sum() > 1 else np.zeros(k.sum())
            ax.plot(xpos + jit, S[k, 1], "o", ms=8, color=col, mec="white", mew=1.2, zorder=3)
            kl = (S[:, 0] == lvl) & ~ok
            if kl.any(): ax.plot(np.full(kl.sum(), xpos + 0.25), S[kl, 1], "x", ms=8, color=INK2, zorder=3)
        mid = np.median(S[ok, 1])
        for xpos, sgn in ((0, 1), (1, -1)):
            ax.plot([xpos - 0.3, xpos + 0.3], [mid + sgn * shift / 2] * 2, color=INK, lw=2, ls=(0, (4, 2)))
        ax.set_xticks([0, 1]); ax.set_xticklabels(["RX +2 counts", "RX -2 counts"]); ax.set_xlim(-0.6, 1.6)
        ax.set_title(lab, color=INK, fontsize=11, loc="left")
    axs[0].set_ylabel("where TX's lock settles in y (DAC counts)", color=INK2)
    axs[1].text(1.42, axs[1].get_ylim()[0], "x = lost", color=INK2, fontsize=8.5, va="bottom")
    fig.suptitle("RX step test, 8 steps each way: dashed = where TX should settle (map x step). "
                 "x follows; y lands on either lobe, or anywhere on the flat top", color=INK, fontsize=11,
                 x=0.01, ha="left")
    fig.tight_layout(); out = os.path.join(RES, "step_test_y_20261217.png"); fig.savefig(out, dpi=130)
    print("saved", out)


if __name__ == "__main__":
    spot_fig(); steps_fig()
