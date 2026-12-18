#!/usr/bin/env python3
"""Actuator 1 (thin flexure, 12-09) vs actuator 2 (stiff, 12-10) frequency response, both
measured from the photodiode with the dither at kp 0 (no camera needed).

a_eff = tip motion at the dither frequency / commanded amplitude, in units of the static
(DC) response: 1 = the tip moves as far as a static command of the same size would. That
normalisation is what makes the two actuators comparable (actuator 1 moves ~2.5 um per
count statically, actuator 2 ~0.1-0.2).
- actuator 1: `dither_freq_response_20261209T153407` (park +-25 counts either side of the
  peak, a 20; slope from the Gaussian fit, +-30 %), via plot_freq_response.analyse.
- actuator 2: `flank_freq_response_20261210T160655_act2` (park on the half-max flank,
  a 60; slope measured from the scan), a_eff = |AB| / (|slope| a).
Phase: offset arbitrary (lock-in reference); each curve is shifted to 0 at its lowest fd.

    python3 t_fta_controller/plot_freq_compare.py
"""
import ast, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from plot_freq_response import analyse, style, INK, INK2  # noqa: E402
RES = os.path.join(os.path.dirname(HERE), "results")
C1, C2 = "#257de0", "#f47230"


def act2(path):
    d = np.load(path, allow_pickle=True); R = d["rows"].astype(float); parks = d["parks"]
    a = ast.literal_eval(str(d["args"])).get("a", 60) if "args" in d.files else 60
    out = {}
    for axis in (0, 1):
        k = R[:, 0] == axis; slope = abs(float(parks[axis][2]))
        rows = {}
        for fd, A, B in R[k][:, [1, 3, 4]]:
            rows.setdefault(fd, []).append((A, B))           # fd 400 measured twice: average
        fds = sorted(rows)
        ab = np.array([np.mean(rows[f], axis=0) for f in fds])
        out[axis] = np.column_stack([fds, np.hypot(ab[:, 0], ab[:, 1]) / (slope * a),
                                     np.degrees(np.arctan2(ab[:, 1], ab[:, 0]))])
    return out, a


def phase0(r):
    ph = np.degrees(np.unwrap(np.radians(r[:, 2])))
    return ph - ph[0]


def main():
    o1 = analyse(os.path.join(RES, "dither_freq_response_20261209T153407.npz"))
    o2, a2 = act2(os.path.join(RES, "flank_freq_response_20261210T160655_act2.npz"))
    amp1 = max(k[1] for k in o1 if k[0] != "slope")
    fig, (m, p) = plt.subplots(2, 1, figsize=(9, 7.4), sharex=True,
                               gridspec_kw=dict(height_ratios=[3, 2], hspace=0.1))
    curves = []
    for axis in (0, 1):
        r = o1[(axis, amp1)]; r = r[np.argsort(r[:, 0])]
        curves.append(("actuator 1 (thin), %s" % "xy"[axis], C1, "-" if axis == 0 else "--", "o", r))
    for axis in (0, 1):
        r = o2[axis]
        curves.append(("actuator 2 (stiff), %s" % "xy"[axis], C2, "-" if axis == 0 else "--", "s", r))
    for lab, col, ls, mk, r in curves:
        m.loglog(r[:, 0], r[:, 1], color=col, ls=ls, lw=2, marker=mk, ms=5, mec="white", mew=1, label=lab)
        p.semilogx(r[:, 0], phase0(r), color=col, ls=ls, lw=2, marker=mk, ms=5, mec="white", mew=1)
        i = np.argmax(r[:, 1]); print("%-24s peak a_eff %.2f at %g Hz; at 200 Hz %.3f; at 400 Hz %s"
              % (lab, r[i, 1], r[i, 0], np.interp(200, r[:, 0], r[:, 1]),
                 "%.3f" % r[r[:, 0] == 400, 1][0] if (r[:, 0] == 400).any() else "n/a"))
    style(m); style(p)
    m.axhline(1, color="#9c9c9c", lw=1, ls=(0, (1, 2)))
    m.text(13, 1.08, "static response", color=INK2, fontsize=8)
    for fd, col, lab, ha, f in ((400, C1, "act. 1 dither\nfd 400", "right", 0.96),
                                (600, C2, "act. 2 dither\nfd 600\n(beyond data)", "left", 1.04)):
        m.axvline(fd, color=col, lw=1, ls=(0, (2, 3)), alpha=0.7)
        m.text(fd * f, 0.0025, lab, color=col, fontsize=8, va="bottom", ha=ha)
    m.set_ylabel("tip motion / commanded (a_eff, 1 = static)", color=INK2, fontsize=10)
    m.set_title("Actuator frequency response from the photodiode: stiffer flexure moves its "
                "resonance from ~30 to ~70 Hz", loc="left", fontsize=11, color=INK)
    m.legend(frameon=False, fontsize=8.5, ncol=2, loc="lower left")
    m.set_ylim(0.002, 5)
    p.set_ylabel("phase (deg, 0 at lowest fd)", color=INK2, fontsize=10)
    p.set_xlabel("dither frequency (Hz)", color=INK2, fontsize=10)
    ticks = [15, 20, 30, 50, 70, 100, 150, 200, 300, 400, 600]
    p.set_xticks(ticks); p.set_xticklabels([str(t) for t in ticks]); p.set_xlim(13, 700)
    fig.text(0.01, 0.005, "act. 1: dither_freq_response_20261209T153407 (a %d)  |  act. 2: "
             "flank_freq_response_20261210T160655_act2 (a %d)  |  absolute a_eff +-30 %%"
             % (amp1, a2), fontsize=7, color=INK2)
    out = os.path.join(RES, "freq_response_actuators.png")
    fig.savefig(out, dpi=130, bbox_inches="tight"); print("saved", out)


if __name__ == "__main__":
    main()
