#!/usr/bin/env python3
"""Lock-in loop step response from a `track_circle.py --steps` run.

For each RX step: the beam's expected TX shift is M @ (RX step, measured from the RX
telemetry); T's lock-in centre (dd xc, yc at 20/s) is projected onto that direction and
normalised to 0 (previous level) -> 1 (full follow). All steps of one RX axis are pooled
(their random phase against the 20/s dd stream gives equivalent-time sampling) and fitted
with r = A (1 - exp(-(t - d) / tau)) for t > d. The RX loop's own response (ROM counts at
~250/s) is fitted the same way, since T cannot follow faster than the beam moves.
Bandwidth of a first-order follower = 1 / (2 pi tau).

    python3 rx_pmw/step_analyze.py results/track_circle_..._steps_*.npz [...]
"""
import sys
import numpy as np
from scipy.optimize import curve_fit


def first_order(t, A, d, tau):
    return np.where(t > d, A * (1 - np.exp(-(t - d) / max(tau, 1e-4))), 0.0)


def fit(t, r):
    try:
        p, _ = curve_fit(first_order, t, r, p0=[1.0, 0.01, 0.05], bounds=([0, -0.05, 0.001], [2, 0.3, 2]))
        return p
    except Exception:
        return [np.nan] * 3


def analyze(path):
    d = np.load(path, allow_pickle=True)
    dd, tel, M = d["dd"], d["rx_tel"], np.asarray(d["M"], float)
    segs = [s for s in d["segs"] if str(s[0]).startswith("step_")]
    res = {}
    for ax in ("rx", "ry"):
        S = [s for s in segs if s[0] == "step_" + ax]
        col = 2 if ax == "rx" else 1                      # rx_tel columns: host_t, ry, rx
        mcol = 0 if ax == "rx" else 1                     # M columns: rx, ry
        tT, rT, tR, rR, settle = [], [], [], [], []
        for i in range(1, len(S)):
            t0, t1 = float(S[i][2]), float(S[i][3]); tp0 = float(S[i - 1][2])
            kp = (tel[:, 0] > t0 - 0.25) & (tel[:, 0] < t0)
            kn = (tel[:, 0] > t1 - 0.25) & (tel[:, 0] < t1)
            if kp.sum() < 3 or kn.sum() < 3: continue
            r0, r1 = np.median(tel[kp, col]), np.median(tel[kn, col])
            if abs(r1 - r0) < 0.5: continue
            k = (tel[:, 0] >= t0) & (tel[:, 0] < t1)
            tR += list(tel[k, 0] - t0); rR += list((tel[k, col] - r0) / (r1 - r0))
            shift = M[:, mcol] * (r1 - r0); u = shift / np.dot(shift, shift)
            dp = (dd[:, 0] > tp0 + 0.5 * (t0 - tp0)) & (dd[:, 0] < t0)
            if dp.sum() < 2: continue
            T0 = np.median(dd[dp][:, 4:6], axis=0)
            k = (dd[:, 0] >= t0) & (dd[:, 0] < t1)
            tT += list(dd[k, 0] - t0); rT += list((dd[k][:, 4:6] - T0) @ u)
            kl = (dd[:, 0] > t1 - 0.2) & (dd[:, 0] < t1)
            if kl.any(): settle.append(np.median((dd[kl][:, 4:6] - T0) @ u))
        tT, rT, tR, rR = map(np.asarray, (tT, rT, tR, rR))
        pT, pR = fit(tT, rT), fit(tR, rR)
        res[ax] = dict(n=len(settle), T=pT, R=pR, settle=np.median(settle) if settle else np.nan,
                       spread=np.std(settle) if settle else np.nan, tT=tT, rT=rT)
    return d, res


def main():
    for p in sys.argv[1:]:
        d, res = analyze(p)
        import ast
        args = ast.literal_eval(str(d["args"]))
        print(p.split("/")[-1], "| args:", {k: v for k, v in args.items()
                                            if k in ("fd", "a", "beta", "kp_x", "kp_y", "phi", "steps")})
        for ax, r in res.items():
            A, dl, tau = r["T"]; Ar, dr, taur = r["R"]
            print("  RX %s steps (n=%d): T follows %.2f (sd %.2f) of the beam shift; T tau %.0f ms delay %.0f ms "
                  "-> ~%.1f Hz | RX itself tau %.0f ms delay %.0f ms"
                  % (ax, r["n"], r["settle"], r["spread"], 1e3 * tau, 1e3 * dl, 1 / (2 * np.pi * tau),
                     1e3 * taur, 1e3 * dr))


if __name__ == "__main__":
    main()
