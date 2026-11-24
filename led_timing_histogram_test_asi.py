#!/usr/bin/env python3
"""
Closed-loop LED control timing test -- ZWO ASI290MM Mini variant.

Same methodology as led_timing_histogram_test.py (command a GPIO toggle,
time until the camera detects it, keep every sample, auto-calibrate ROI/
threshold, optional random pre-command delay to decorrelate from the
camera's own clock) -- but against the ZWO ASI290MM Mini (USB, via zwoasi/
libASICamera2) instead of the Pi's CSI OV9281. See that script and
CLAUDE.md's 2026-11-19 entry for the full backstory on why every one of
these design choices exists (the frame-cadence-quantization finding, and
especially the self-entrainment bug that made the immediate-re-command
default understate a real failure on one Pi camera mode -- the same
default/"random" option is kept here for direct comparability, but
"random" is the one that actually produced a trustworthy verdict there).

Real differences from the Picamera2/OV9281 version, not just a camera
swap:
  - No byte-interleaving fix needed. zwoasi/libASICamera2 hand back clean,
    ready-to-use arrays directly -- the OV9281's raw-buffer-delivered-as-
    R16 quirk (see camera_preview.py's docstring) is a Picamera2/OV9281-
    specific issue, not present here.
  - No FrameDurationLimits-style control to LOCK a fixed frame period.
    This camera's achieved frame rate just emerges from exposure + sensor
    readout + USB transfer time, whatever that happens to be -- there's
    nothing to set it to a validated floor the way MODE_640_100_ROI's
    1050us was for the OV9281. Instead, the real achieved frame period is
    MEASURED empirically during the auto-calibration pass (timestamping
    each calibration capture) and that measured value is what feeds the
    random-delay span, printed, and saved to the npz -- an estimate, not
    a configured guarantee.
  - Full sensor only, no ROI/binning modes (yet). A quick live check
    (asi290_preview.py) found ~6.3fps at the exposure/gain used to align
    the LED, over USB2 ("High Speed", not USB3, per lsusb). A real
    exposure sweep (50-10000us) afterward found exposure makes NO
    difference to frame rate at all -- flat ~16.3-16.5fps across the
    whole range -- so exposure was never the bottleneck; a separate
    BANDWIDTHOVERLOAD sweep found THAT was the real lever (80->94->100
    measured as 16.3->19.2->19.3fps, plateauing by 94). Even at that
    ceiling, full resolution only reaches ~19.2fps (~52ms period) --
    nowhere near the 10ms target, confirming ROI/binning (less data per
    frame, not a different USB setting) is the next real lever, same
    order as the OV9281 investigation (full sensor first, binned ROI
    modes next, not the other way around).
  - GPIOCHIP=0, not camera_view_tool.py's/led_timing_histogram_test.py's
    hardcoded GPIOCHIP=4 -- confirmed via `gpiodetect` that gpiochip4 no
    longer exists on this boot at all (RP1 renumbered to gpiochip0). Both
    of those other scripts are stale on this point as of this entry; not
    fixed here since that's out of scope for a new script, flagging so it
    isn't forgotten.

Usage:
  python3 led_timing_histogram_test_asi.py [duration_s] [exposure_us] [gain] [random_delay] [roi_wh] [bin]
    duration_s     total test window, default 10.0
    exposure_us    overrides DEFAULT_EXPOSURE_US (default 1000) -- does NOT
                   meaningfully affect frame rate (measured flat across
                   50-10000us, see module docstring); kept short mainly to
                   minimize motion blur, not for speed
    gain           overrides DEFAULT_GAIN (default 150)
    random_delay   pass the literal string "random" to insert a random
                   delay (0 to RANDOM_DELAY_PERIODS x the MEASURED frame
                   period) before each command instead of firing
                   immediately after detecting the previous toggle -- see
                   led_timing_histogram_test.py's docstring/CLAUDE.md for
                   why this matters; any other value (or omitting it)
                   keeps the default immediate-re-command behavior.
    roi_wh         e.g. "640x480" -- windows the sensor to a smaller,
                   CENTERED crop via cam.set_roi() before calibration (so
                   calibration/detection just run in the new window's own
                   coordinates, no recentering-on-the-LED logic needed --
                   see module docstring on why centered-by-default is a
                   safe bet here). Width must be a multiple of 8, height a
                   multiple of 2 (ASI SDK requirement); omit for full
                   sensor (1936x1096).
    bin            binning factor, 1 or 2 (this camera's SupportedBins) --
                   only meaningful together with roi_wh, since set_roi()
                   applies ROI coordinates AFTER binning. Default 1.

Install:  pip install --break-system-packages zwoasi opencv-python numpy matplotlib lgpio
Requires the ZWO ASI SDK already installed (libASICamera2.so + udev rule
-- see CLAUDE.md for how this was set up on this Pi).
"""

import random
import statistics
import sys
import time
from datetime import datetime, timezone

import lgpio
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import zwoasi as asi

# ── Config ────────────────────────────────────────────────────────────────
LED_PIN  = 22             # BCM -- same pin as camera_view_tool.py's heartbeat
GPIOCHIP = 0              # the RP1 GPIO controller -- confirmed via
                            # `gpiodetect` on THIS boot, NOT the stale
                            # GPIOCHIP=4 the Pi-camera version of this
                            # script (and camera_view_tool.py) still has
                            # hardcoded (see module docstring)

SDK_PATH = "/usr/local/lib/libASICamera2.so"
DEFAULT_EXPOSURE_US = 1000  # 1ms -- exposure turned out NOT to be the real
                              # throughput lever (measured: frame rate stays
                              # flat ~16.3-16.5fps across the entire
                              # 50us-10000us range, see CLAUDE.md), so this
                              # is just "short enough to minimize blur,"
                              # kept well above the floor where ON/OFF
                              # separation might start to suffer, not tuned
                              # for speed
DEFAULT_GAIN = 150
BANDWIDTHOVERLOAD = 94  # THIS is the real lever: measured frame rate at
                          # full resolution going 80->94->100 was
                          # 16.3->19.2->19.3fps -- 94 sits right at the
                          # plateau with a little margin below the literal
                          # max, not 80 (zwoasi's own conservative example
                          # default, which this script copied without
                          # testing until the real sweep above)

ROI_BOX_SIZE   = 40   # pixels, matches led_timing_histogram_test.py's convention
CALIB_FRAMES   = 15   # frames averaged per LED state during auto-calibration
CALIB_SETTLE_S = 0.2  # settle time after toggling the LED before sampling
MIN_SEPARATION = 0.20  # same relative-separation sanity check as the
                         # Pi-camera version / led_calibrate_raw.py
MIN_ABSOLUTE_ON = 10   # also require a real positive ON reading when
                         # off_mean is exactly 0 -- see the real bug this
                         # caught live: the original off_mean<=0 check
                         # treated a true-zero background as automatically
                         # "poor separation" (since on_mean/off_mean is a
                         # divide-by-zero), when a clean black background
                         # plus any clearly positive ON reading is actually
                         # the BEST possible separation, not a bad one --
                         # this camera's RAW8 format genuinely reads true
                         # zero with the LED off, unlike the OV9281's
                         # raw background (always in the thousands), which
                         # is why this script hit the bug and the Pi
                         # version never did

TIMEOUT_S = 1.0  # safety: max wait for a single detection before forcing
                   # a flip anyway

DEFAULT_DURATION_S = 10.0

RANDOM_DELAY_PERIODS = 3  # see led_timing_histogram_test.py's identical
                            # constant -- same reasoning, just applied to
                            # this camera's MEASURED (not configured)
                            # frame period


def plot_histogram(lat_ms, directions, timeouts, n, test_duration_s, led_pin,
                    random_delay_enabled, png_path):
    """Identical to led_timing_histogram_test.py's plot_histogram() --
    duplicated rather than imported, per this project's established
    convention for camera-specific sibling scripts (see that script's own
    docstring on why; importing would also pull in its Picamera2 setup at
    module scope)."""
    lat_arr = np.array(lat_ms)
    directions = np.array(directions)
    on_lat = lat_arr[directions == 1]
    off_lat = lat_arr[directions == 0]

    fig, ax = plt.subplots(figsize=(9, 5.5))
    bins = min(50, max(10, n // 10))
    ax.hist(lat_arr, bins=bins, color="#4C72B0", alpha=0.75, label=f"all (n={n})")
    if len(on_lat) and len(off_lat):
        ax.hist(on_lat, bins=bins, color="#55A868", alpha=0.5, label=f"OFF->ON (n={len(on_lat)})")
        ax.hist(off_lat, bins=bins, color="#C44E52", alpha=0.5, label=f"ON->OFF (n={len(off_lat)})")
    ax.set_xlabel("Command -> detection latency (ms)")
    ax.set_ylabel("Count")
    title_tag = "random pre-command delay" if random_delay_enabled else "immediate re-command"
    ax.set_title(f"LED (GPIO{led_pin}) toggle-to-ASI290MM-detection latency, n={n}, "
                 f"{test_duration_s:.0f}s window, {title_tag}")
    ax.legend(loc="upper left")
    ax.grid(alpha=0.3)

    lat_sorted = sorted(lat_ms)

    def pct(p):
        return lat_sorted[min(int(p * n), n - 1)]

    stats_text = (
        f"mean={statistics.mean(lat_ms):.2f}ms  median={statistics.median(lat_ms):.2f}ms\n"
        f"p95={pct(0.95):.2f}ms  p99={pct(0.99):.2f}ms  max={lat_sorted[-1]:.2f}ms\n"
        f"timeouts={timeouts}"
    )
    ax.text(0.98, 0.97, stats_text, transform=ax.transAxes, ha="right", va="top",
            fontsize=9, bbox=dict(boxstyle="round", facecolor="white", alpha=0.8))
    fig.tight_layout()
    fig.savefig(png_path, dpi=150)
    plt.close(fig)


# ── Args ─────────────────────────────────────────────────────────────────
if len(sys.argv) > 2 and sys.argv[1] == "--replot":
    _npz_path = sys.argv[2]
    _d = np.load(_npz_path)
    _lat_ms = list(_d["latencies_s"] * 1000)
    _png_path = _npz_path.rsplit(".", 1)[0] + ".png"
    _test_duration_s = float(_d["test_duration_s"]) if "test_duration_s" in _d else (
        float(_d["detect_times"][-1] - _d["command_times"][0]) if len(_lat_ms) else 0.0)
    plot_histogram(
        lat_ms=_lat_ms,
        directions=_d["directions"],
        timeouts=int(_d["timeouts"]),
        n=len(_lat_ms),
        test_duration_s=_test_duration_s,
        led_pin=int(_d["led_pin"]),
        random_delay_enabled=bool(_d["random_delay_enabled"]) if "random_delay_enabled" in _d else False,
        png_path=_png_path,
    )
    print(f"Replotted {_npz_path} -> {_png_path}")
    raise SystemExit(0)

TEST_DURATION_S = float(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_DURATION_S
EXPOSURE_US = int(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_EXPOSURE_US
GAIN = int(sys.argv[3]) if len(sys.argv) > 3 else DEFAULT_GAIN
RANDOM_DELAY_ENABLED = len(sys.argv) > 4 and sys.argv[4] == "random"
ROI_WH = None
if len(sys.argv) > 5:
    _rw, _rh = sys.argv[5].lower().split("x")
    ROI_WH = (int(_rw), int(_rh))
BIN = int(sys.argv[6]) if len(sys.argv) > 6 else 1

# ── Setup ────────────────────────────────────────────────────────────────
gpio = lgpio.gpiochip_open(GPIOCHIP)
lgpio.gpio_claim_output(gpio, LED_PIN, 0)

asi.init(SDK_PATH)
if asi.get_num_cameras() == 0:
    raise SystemExit("No ASI cameras found -- check the USB connection "
                      "and that the udev rule (99-asi.rules) is installed.")

cam = asi.Camera(0)
props = cam.get_camera_property()
print(f"Camera: {props['Name']}  {props['MaxWidth']}x{props['MaxHeight']}  "
      f"mono={not props['IsColorCam']}  bit_depth={props['BitDepth']}")
print(f"Exposure: {EXPOSURE_US}us ({EXPOSURE_US/1000:.1f}ms)  Gain: {GAIN}")

cam.set_image_type(asi.ASI_IMG_RAW8)
cam.set_control_value(asi.ASI_EXPOSURE, EXPOSURE_US)
cam.set_control_value(asi.ASI_GAIN, GAIN)
cam.set_control_value(asi.ASI_BANDWIDTHOVERLOAD, BANDWIDTHOVERLOAD)

if ROI_WH is not None or BIN != 1:
    roi_w, roi_h = ROI_WH if ROI_WH is not None else (None, None)
    # set_roi()'s own width%8/height%2 validation raises ValueError before
    # touching the camera if these are wrong -- let that propagate rather
    # than silently rounding, so a bad value is caught immediately instead
    # of quietly cropping to something slightly different than requested.
    cam.set_roi(width=roi_w, height=roi_h, bins=BIN)
    whbi = cam.get_roi_format()
    start_x, start_y = cam.get_roi_start_position()
    print(f"ROI: {whbi[0]}x{whbi[1]} bin={whbi[2]} at ({start_x},{start_y}) "
          f"(centered, see module docstring)")
else:
    print(f"ROI: full sensor {props['MaxWidth']}x{props['MaxHeight']}, no binning")

cam.start_video_capture()


def set_led(state: int):
    lgpio.gpio_write(gpio, LED_PIN, state)


MAIN_LOOP_TIMEOUT_MS = None  # set after calibration, once MEASURED_FRAME_PERIOD_S
                               # is known -- see below. None means "still in
                               # calibration, use the exposure-based formula."


def capture_timeout_ms():
    # SDK's own suggested timeout: 2x exposure + 500ms. Fine for calibration
    # (a handful of calls, not latency-sensitive), but at EXPOSURE_US=1000
    # this is 502ms -- vastly oversized once the real test loop is running
    # at a measured frame period of ~1-3ms (small ROIs). A single transient
    # capture timeout at that size would then block the test loop for up to
    # 502ms, ballooning whatever toggle's latency happened to be in flight at
    # the time into a corrupted multi-hundred-ms outlier (seen for real: a
    # 320x240 run's max jumped to 503.522ms against a clean p99 of 6.126ms).
    # Once MAIN_LOOP_TIMEOUT_MS is set (after calibration measures the real
    # frame period), use that instead.
    if MAIN_LOOP_TIMEOUT_MS is not None:
        return MAIN_LOOP_TIMEOUT_MS
    return int(EXPOSURE_US / 1000 * 2 + 500)


def capture_frame():
    return cam.capture_video_frame(timeout=capture_timeout_ms())


def capture_mean_frame(n):
    """Average n consecutive captures, timestamping each one -- the
    averaging cuts per-frame sensor noise out of the calibration pass
    (same purpose as led_timing_histogram_test.py's identical function);
    the timestamps let the caller measure this camera's REAL achieved
    frame period, which there's no control to configure directly (see
    module docstring)."""
    acc = None
    timestamps = []
    for _ in range(n):
        f = capture_frame().astype(np.float64)
        timestamps.append(time.monotonic())
        acc = f if acc is None else acc + f
    return acc / n, timestamps


# ── Auto-calibrate ROI + THRESHOLD (+ measure the real frame period) ────
print(f"Auto-calibrating ROI/threshold for GPIO{LED_PIN} "
      f"({CALIB_FRAMES} frames/state)...")

set_led(0)
time.sleep(CALIB_SETTLE_S)
off_frame, off_timestamps = capture_mean_frame(CALIB_FRAMES)

set_led(1)
time.sleep(CALIB_SETTLE_S)
on_frame, on_timestamps = capture_mean_frame(CALIB_FRAMES)

set_led(0)  # park off while we finish setting up

all_timestamps = sorted(off_timestamps + on_timestamps)
periods = [all_timestamps[i+1] - all_timestamps[i] for i in range(len(all_timestamps)-1)]
MEASURED_FRAME_PERIOD_S = statistics.median(periods) if periods else 0.0
print(f"  measured frame period: {MEASURED_FRAME_PERIOD_S*1000:.2f}ms "
      f"(~{1/MEASURED_FRAME_PERIOD_S:.1f}fps, median of {len(periods)} samples)")

# Switch the main test loop's capture timeout from the oversized exposure-
# based formula (see capture_timeout_ms()'s comment) to one scaled off the
# REAL measured frame period -- generous enough to absorb normal jitter
# (20x the median period) without ever approaching the exposure-based
# formula's ~500ms, so a single transient capture timeout can no longer
# corrupt a toggle's latency into a multi-hundred-ms outlier. Floored at
# 50ms for safety at larger/slower ROIs where 20x the period might still be
# quite small relative to USB/driver jitter.
MAIN_LOOP_TIMEOUT_MS = max(50, int(MEASURED_FRAME_PERIOD_S * 1000 * 20)) if MEASURED_FRAME_PERIOD_S > 0 else 500
print(f"  main-loop capture timeout: {MAIN_LOOP_TIMEOUT_MS}ms")

diff = on_frame - off_frame
peak_y, peak_x = np.unravel_index(np.argmax(diff), diff.shape)

half = ROI_BOX_SIZE // 2
h, w = off_frame.shape
rx = int(np.clip(peak_x - half, 0, w - ROI_BOX_SIZE))
ry = int(np.clip(peak_y - half, 0, h - ROI_BOX_SIZE))
rw = rh = ROI_BOX_SIZE
ROI = (rx, ry, rw, rh)

off_mean = float(off_frame[ry:ry+rh, rx:rx+rw].mean())
on_mean = float(on_frame[ry:ry+rh, rx:rx+rw].mean())
THRESHOLD = (off_mean + on_mean) / 2

print(f"  peak diff pixel: (x={peak_x}, y={peak_y}), diff={diff[peak_y, peak_x]:.2f}")
print(f"  ROI: {ROI}")
print(f"  OFF mean={off_mean:.2f}  ON mean={on_mean:.2f}  THRESHOLD={THRESHOLD:.2f}")

if off_mean <= 0:
    # A true-zero background isn't itself bad -- it's the cleanest
    # possible case, AS LONG AS on_mean is clearly positive too (not two
    # near-zero noise reads). See MIN_ABSOLUTE_ON's comment for why this
    # branch exists separately from the relative check below.
    separation_poor = on_mean < MIN_ABSOLUTE_ON
else:
    separation_poor = (on_mean - off_mean) / off_mean < MIN_SEPARATION

if separation_poor:
    print(f"\nWARNING: ON/OFF separation is poor ({off_mean:.2f} -> {on_mean:.2f}) "
          f"-- check the LED is actually in frame, exposure/gain, and ambient "
          f"light before trusting results from this run.\n")
else:
    print("  Separation looks good.\n")

# Debug snapshot -- same purpose as led_timing_histogram_test.py's, but
# this camera's LED hasn't been checked for the OV9281's full-frame-
# saturation behavior yet, so render from on_frame first; if it turns out
# saturated the same way, this will look blank/flat and off_frame should
# be used instead (see that script's comment on why).
debug = np.empty_like(on_frame, dtype=np.uint8)
import cv2  # local import -- only this one spot needs cv2
cv2.normalize(on_frame.astype(np.uint16), debug, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
debug_bgr = cv2.cvtColor(debug, cv2.COLOR_GRAY2BGR)
cv2.rectangle(debug_bgr, (rx, ry), (rx + rw, ry + rh), (0, 255, 0), 2)
cv2.imwrite("led_timing_histogram_asi_roi_debug.png", debug_bgr)
print("Saved led_timing_histogram_asi_roi_debug.png (ON-state frame) -- "
      "confirm the green box's position looks reasonable in the real scene; "
      "if it looks blank/flat, this LED floods the frame the same way the "
      "OV9281 one did -- see led_timing_histogram_test.py's comment.\n")


def brightness() -> float:
    frame = capture_frame()
    return float(np.mean(frame[ry:ry+rh, rx:rx+rw]))


def is_on(b: float) -> bool:
    return b > THRESHOLD


# ── Closed-loop toggle test -- keep every sample ────────────────────────
latencies_s = []
command_times = []
detect_times = []
directions = []
timeouts = 0
capture_errors = 0

RANDOM_DELAY_MAX_S = RANDOM_DELAY_PERIODS * MEASURED_FRAME_PERIOD_S

target = 1
set_led(target)
command_time = time.monotonic()

test_start = time.monotonic()
mode_tag = (f"RANDOM pre-command delay enabled (0-{RANDOM_DELAY_MAX_S*1000:.2f}ms, "
            f"{RANDOM_DELAY_PERIODS}x measured frame period) -- decorrelating "
            f"command phase from the camera's clock" if RANDOM_DELAY_ENABLED else
            "immediate re-command (default) -- command phase stays entrained "
            "to the camera's own clock, see led_timing_histogram_test.py / CLAUDE.md")
print(f"Running closed-loop toggle test for {TEST_DURATION_S}s, "
      f"threshold={THRESHOLD:.2f}, keeping every sample")
print(f"  {mode_tag}\n")

try:
    while True:
        now = time.monotonic()
        if now - test_start >= TEST_DURATION_S:
            break

        try:
            b = brightness()
        except asi.ZWO_Error as e:
            # A transient capture timeout/USB hiccup shouldn't lose
            # everything collected so far -- log it and keep going, same
            # degrade-gracefully convention this project uses for I2C
            # send failures elsewhere (e.g. camera_view_tool.py).
            capture_errors += 1
            if capture_errors == 1 or capture_errors % 50 == 0:
                print(f"  WARNING: capture error ({e}) -- {capture_errors} so far, retrying")
            continue
        detected = is_on(b)

        if detected == bool(target):
            detect_time = time.monotonic()
            latency = detect_time - command_time
            latencies_s.append(latency)
            command_times.append(command_time)
            detect_times.append(detect_time)
            directions.append(target)

            target ^= 1
            if RANDOM_DELAY_ENABLED:
                time.sleep(random.uniform(0, RANDOM_DELAY_MAX_S))
            set_led(target)
            command_time = time.monotonic()

        elif now - command_time > TIMEOUT_S:
            timeouts += 1
            print(f"  WARNING: timed out waiting for {'ON' if target else 'OFF'} "
                  f"(last brightness={b:.1f}) -- forcing flip")
            target ^= 1
            set_led(target)
            command_time = time.monotonic()

except KeyboardInterrupt:
    pass

finally:
    n = len(latencies_s)
    lat_ms = sorted(x * 1000 for x in latencies_s)

    def pct(p):
        return lat_ms[min(int(p * n), n - 1)]

    print("\n── Summary ──────────────────────────────")
    print(f"  Toggles detected: {n}  (timeouts: {timeouts}, capture errors: {capture_errors})")
    if n:
        print(f"  Latency (ms): mean={statistics.mean(lat_ms):.3f}  "
              f"median={statistics.median(lat_ms):.3f}  "
              f"std={statistics.pstdev(lat_ms) if n > 1 else 0.0:.3f}  "
              f"min={lat_ms[0]:.3f}  p95={pct(0.95):.3f}  "
              f"p99={pct(0.99):.3f}  max={lat_ms[-1]:.3f}")

    if len(detect_times) > 1:
        detect_periods = [detect_times[i+1] - detect_times[i] for i in range(len(detect_times)-1)]
        mean_p = statistics.mean(detect_periods)
        freq = 1.0 / mean_p if mean_p else float("nan")
        print(f"  Effective closed-loop toggle frequency: {freq:.2f} Hz "
              f"(full ON+OFF cycle: {2*mean_p*1000:.1f} ms)")
    print("─────────────────────────────────────────")

    cam.stop_video_capture()
    set_led(0)
    cam.close()
    lgpio.gpiochip_close(gpio)

    if n:
        ts = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        tag = "_random" if RANDOM_DELAY_ENABLED else ""
        npz_path = f"results/led_timing_histogram_asi{tag}_{ts}.npz"
        png_path = f"results/led_timing_histogram_asi{tag}_{ts}.png"

        np.savez(
            npz_path,
            latencies_s=np.array(latencies_s),
            command_times=np.array(command_times),
            detect_times=np.array(detect_times),
            directions=np.array(directions),
            timeouts=timeouts,
            capture_errors=capture_errors,
            led_pin=LED_PIN,
            roi=np.array(ROI),
            threshold=THRESHOLD,
            exposure_us=EXPOSURE_US,
            gain=GAIN,
            bandwidthoverload=BANDWIDTHOVERLOAD,
            camera_roi_wh=np.array(ROI_WH) if ROI_WH is not None else np.array((props["MaxWidth"], props["MaxHeight"])),
            camera_bin=BIN,
            measured_frame_period_s=MEASURED_FRAME_PERIOD_S,
            random_delay_enabled=RANDOM_DELAY_ENABLED,
            test_duration_s=TEST_DURATION_S,
        )
        print(f"Saved raw samples: {npz_path}")

        plot_histogram(
            lat_ms=lat_ms,
            directions=directions,
            timeouts=timeouts,
            n=n,
            test_duration_s=TEST_DURATION_S,
            led_pin=LED_PIN,
            random_delay_enabled=RANDOM_DELAY_ENABLED,
            png_path=png_path,
        )
        print(f"Saved histogram: {png_path}")
    else:
        print("No samples collected -- nothing saved.")
