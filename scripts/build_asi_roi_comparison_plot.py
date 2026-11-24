#!/usr/bin/env python3
"""
Combined multi-panel comparison of the ZWO ASI290MM Mini closed-loop LED
timing results across a range of camera ROI sizes, matching this project's
established multi-mode comparison convention (see
led_timing_histogram_mode_comparison_random.png for the OV9281 equivalent).

Each panel is one ROI size's latency histogram (same data/metrics already
in each run's own led_timing_histogram_asi_random_*.npz); a final panel
plots mean/p99/max latency vs. ROI pixel count to show the speed-vs-size
trend at a glance.

Run with no args -- the specific npz files are hardcoded below, picked as
the cleanest (lowest capture-error count) run at each size from the
2026-11-24 sweep. Regenerate by editing RUNS if a size gets rerun.
"""

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

RESULTS = "results/"

# (label, npz filename, note)
RUNS = [
    ("1936x1096 (full sensor)", "led_timing_histogram_asi_random_20261124T193222Z.npz", None),
    ("800x600",                 "led_timing_histogram_asi_random_20261124T193245Z.npz", None),
    ("640x480",                 "led_timing_histogram_asi_random_20261124T193306Z.npz", None),
    ("320x240",                 "led_timing_histogram_asi_random_20261124T193836Z.npz", None),
    ("160x120",                 "led_timing_histogram_asi_random_20261124T193925Z.npz", None),
    ("96x72",                   "led_timing_histogram_asi_random_20261124T193942Z.npz", None),
    ("64x96",                   "led_timing_histogram_asi_random_20261124T194025Z.npz",
     "1 transient capture timeout (bounded to ~52ms by the main-loop\ntimeout fix, not a 500ms+ corruption) -- see max"),
]

fig, axes = plt.subplots(2, 4, figsize=(24, 7))
axes = axes.flatten()

pixel_counts = []
means = []
p99s = []
maxs = []
labels = []

for i, (label, fname, note) in enumerate(RUNS):
    d = np.load(RESULTS + fname, allow_pickle=True)
    lat_ms = d["latencies_s"] * 1000.0
    roi_wh = d["camera_roi_wh"]
    period_ms = float(d["measured_frame_period_s"]) * 1000.0
    n = len(lat_ms)

    ax = axes[i]
    ax.hist(lat_ms, bins=60, color="#3b7dd8", edgecolor="none")
    mean, median, p99, mx = lat_ms.mean(), np.median(lat_ms), np.percentile(lat_ms, 99), lat_ms.max()
    ax.axvline(mean, color="red", linestyle="--", linewidth=1, label=f"mean={mean:.2f}ms")
    ax.axvline(p99, color="orange", linestyle=":", linewidth=1, label=f"p99={p99:.2f}ms")
    ax.set_title(f"{label}  (n={n}, frame period={period_ms:.2f}ms)", fontsize=10)
    ax.set_xlabel("latency (ms)")
    ax.set_ylabel("count")
    ax.legend(fontsize=8, loc="upper right")
    if note:
        ax.text(0.98, 0.55, note, transform=ax.transAxes, fontsize=7,
                ha="right", va="top", color="darkred", wrap=True)

    pixel_counts.append(int(roi_wh[0]) * int(roi_wh[1]))
    means.append(mean)
    p99s.append(p99)
    maxs.append(mx)
    labels.append(label)

# Final panel: latency vs. ROI pixel count (log-x), the summary trend.
ax = axes[7]
order = np.argsort(pixel_counts)
px = np.array(pixel_counts)[order]
m = np.array(means)[order]
p = np.array(p99s)[order]
mx = np.array(maxs)[order]
ax.plot(px, m, "o-", label="mean", color="red")
ax.plot(px, p, "s-", label="p99", color="orange")
ax.plot(px, mx, "^--", label="max", color="gray", alpha=0.6)
ax.set_xscale("log")
ax.set_xlabel("ROI pixel count (log scale)")
ax.set_ylabel("latency (ms)")
ax.set_title("Latency vs. ROI size", fontsize=10)
ax.axhline(10, color="black", linestyle=":", linewidth=1, alpha=0.5)
ax.text(px[0], 10.3, "10ms target", fontsize=7, alpha=0.7)
ax.legend(fontsize=8)

plt.tight_layout()
out_path = RESULTS + "led_timing_histogram_asi_roi_comparison.png"
plt.savefig(out_path, dpi=120)
print(f"Saved {out_path}")
