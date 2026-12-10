#!/usr/bin/env python3
"""Plot a dither_freq_response run: T tip motion per commanded count (a_eff) and phase vs
dither frequency, per axis and amplitude.

    python3 t_fta_controller/plot_freq_response.py results/dither_freq_response_<stamp>.npz

a_eff = |dAB| / (slope x a). The slope at each park point is estimated from the Gaussian
fit width and the PD mean there (fd 200 rows, where the dither barely moves the tip):
P = P0 exp(-2 r^2/w^2)  ->  r = w sqrt(-ln(P/P0)/2),  dP/dr = P 4 r / w^2.
The scan P0 is lower than the true peak (hysteresis), so a_eff is approximate (+-30 %);
the shape vs fd and the ratios are what to compare between actuators.
"""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

COL = {0: "#257de0", 1: "#f47230"}          # x, y: categorical slots 1, 2 (validated pair)
INK, INK2, GRID, REF = "#1a1a1a", "#5c5c5c", "#e6e6e6", "#9c9c9c"
LS = {5: ":", 10: "--", 20: "-"}


def style(ax):
    ax.grid(True, which="both", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(REF)
    ax.tick_params(colors=INK2, labelsize=8)


def analyse(path):
    d = np.load(path, allow_pickle=True)
    R, sp = d["rows"], d["spot"]
    P0, w = sp[0], {0: abs(sp[3]), 1: abs(sp[4])}
    out = {}
    for axis in (0, 1):
        k = (R[:, 0] == axis) & (R[:, 2] == R[:, 2].max())
        slopes = []
        for side in (+1, -1):
            P = np.median(R[k & (R[:, 4] == side), 7])
            q = min(P / P0, 0.97)
            r = w[axis] * np.sqrt(-np.log(q) / 2)
            slopes.append(P * 4 * r / w[axis] ** 2)
        slope = np.mean(slopes)
        for amp in sorted(set(R[R[:, 0] == axis, 1].astype(int))):
            fds = sorted(set(R[(R[:, 0] == axis) & (R[:, 1] == amp), 2]))
            rows = []
            for fd in fds:
                m = (R[:, 0] == axis) & (R[:, 1] == amp) & (R[:, 2] == fd)
                p, n = R[m & (R[:, 4] == 1)][0], R[m & (R[:, 4] == -1)][0]
                dA, dB = (p[5] - n[5]) / 2, (p[6] - n[6]) / 2
                rows.append((fd, np.hypot(dA, dB) / slope / amp, np.degrees(np.arctan2(dB, dA))))
            out[(axis, amp)] = np.array(rows)
        out[("slope", axis)] = slope
    return out


def main():
    path = sys.argv[1]
    o = analyse(path)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 7), sharex=True, facecolor="white",
                                 gridspec_kw=dict(height_ratios=[3, 2], hspace=0.12))
    for (key, r) in o.items():
        if key[0] == "slope":
            continue
        axis, amp = key
        lab = "%s  a %d" % ("xy"[axis], amp)
        a1.loglog(r[:, 0], r[:, 1], color=COL[axis], ls=LS.get(amp, "-"), lw=2, marker="o", ms=4.5,
                  mec="white", mew=1, label=lab)
        ph = np.degrees(np.unwrap(np.radians(r[:, 2])[::-1]))[::-1]
        a2.semilogx(r[:, 0], ph, color=COL[axis], ls=LS.get(amp, "-"), lw=2, marker="o", ms=4.5,
                    mec="white", mew=1)
    style(a1)
    style(a2)
    a1.set_ylabel("tip motion per commanded count (a_eff)", fontsize=9, color=INK2)
    a1.set_title("T actuator response from the photodiode (dither at kp 0, parked on the spot slope)",
                 loc="left", fontsize=11, color=INK)
    a1.legend(frameon=False, fontsize=8, ncol=2, loc="lower left")
    a2.set_ylabel("phase of PD response (deg, offset arbitrary)", fontsize=9, color=INK2)
    a2.set_xlabel("dither frequency fd (Hz)", fontsize=9, color=INK2)
    a2.set_xticks([15, 20, 30, 40, 60, 80, 120, 200])
    a2.set_xticklabels(["15", "20", "30", "40", "60", "80", "120", "200"])
    fig.text(0.01, 0.005, "%s  |  slopes x %.0f, y %.0f ADC/count (Gaussian estimate, +-30 %%)"
             % (path.split("/")[-1], o[("slope", 0)], o[("slope", 1)]), fontsize=7, color=INK2)
    out = path.replace(".npz", "_bode.png")
    fig.savefig(out, dpi=130, bbox_inches="tight")
    print(out)
    for (key, r) in o.items():
        if key[0] != "slope":
            i = r[:, 1].argmax()
            print("%s a %2d: peak a_eff %.2f at %g Hz; at 200 Hz %.4f (ratio %.0f)"
                  % ("xy"[key[0]], key[1], r[i, 1], r[i, 0], r[-1, 1], r[i, 1] / r[-1, 1]))


if __name__ == "__main__":
    main()
