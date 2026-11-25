#!/usr/bin/env python3
"""
Headless capture -> centroid -> I2C stream to the Nucleo, using the ZWO
ASI290MM Mini instead of this project's Pi CSI cameras (OV9281). Direct
analog of beam_position_streamer.py, reusing the same NucleoLink (I2C is
camera-agnostic -- it just takes real pixel coordinates) but with its own
capture/detection path, since this camera's SDK (zwoasi/libASICamera2) and
frame format are completely different from Picamera2's raw-R16 captures.

First light on this camera's view of the real FTA beam (not the LED timing
test target) was confirmed 2026-11-24: the beam shows up as a real,
concentrated bright spot with a visible diffraction/speckle pattern (not
flat noise), and it moved by >1000px when dac_y was jogged from the open-
loop floor (95) to 2048 -- this is genuinely the steered beacon, not an
artifact.

No ROI calibration/binning tuning has been done yet for this camera in
this role (unlike the OV9281, which went through extensive ROI-speed
characterization before being trusted for real tracking) -- this script
defaults to a wide, slow-but-safe capture (full sensor or a generous
centered window) so the beam can't be lost while its real operating range
on THIS camera's sensor is still being mapped out. Narrow the ROI once
that range is known, the same lesson this project already learned once
on the OV9281 (see CLAUDE.md's "fps root-cause" section: full-sensor
detection cost, not I2C, was the original bottleneck there too).

Usage:
    python3 beam_position_streamer_asi.py [--roi WxH] [--exposure-us N]
        [--gain N] [--threshold N] [--duration SEC] [--dry-run]

--dry-run detects and prints without touching the Nucleo at all, same
convention as beam_position_streamer.py.
"""

import argparse
import sys
import time

import numpy as np
import zwoasi as asi

from nucleo_i2c_sender import NucleoLink

SDK_PATH = "/usr/local/lib/libASICamera2.so"

DEFAULT_EXPOSURE_US = 10000  # 10ms -- confirmed to show the real beam as a
                                # clean, non-saturating blob; this is a BEAM
                                # (speckled, lower peak-to-background ratio
                                # than the flooding LED), not the LED test
                                # target, so the LED tests' 1ms default
                                # doesn't carry over here
DEFAULT_GAIN = 150
BANDWIDTHOVERLOAD = 94  # established value from the LED timing sweep

# Absolute 8-bit threshold for "this pixel is part of the beam spot," not a
# relative/auto-calibrated one (unlike led_timing_histogram_test_asi.py's
# ON/OFF-frame calibration -- there's no clean "LED off" reference state
# for a continuously-present beam). 50 was comfortably above background
# (idle-frame background was ~0) and comfortably below the beam's observed
# peak (255, saturated) in the first-light check.
DEFAULT_THRESHOLD = 50

MIN_BLOB_PIXELS = 5  # fewer than this and the "detection" is probably just
                       # sensor noise crossing threshold, not a real blob


def find_beam_centroid(frame: np.ndarray, threshold: int):
    """Intensity-weighted centroid over all pixels above threshold, the
    same technique this project's Pi-camera scripts use (find_beam_blob),
    simplified since this camera's frames need no byte-interleaving fix
    (zwoasi hands back clean 2D uint8 arrays directly, unlike Picamera2's
    raw-R16 captures -- see camera_preview.py's docstring for that
    OV9281-specific issue, which does not apply here).

    Returns (cx, cy, valid) in frame-pixel coordinates.
    """
    mask = frame > threshold
    n = int(mask.sum())
    if n < MIN_BLOB_PIXELS:
        return 0.0, 0.0, False

    ys, xs = np.nonzero(mask)
    weights = frame[ys, xs].astype(np.float64)
    cx = float(np.sum(xs * weights) / np.sum(weights))
    cy = float(np.sum(ys * weights) / np.sum(weights))
    return cx, cy, True


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--roi", default=None, help="WxH, e.g. 800x600 (default: full sensor)")
    ap.add_argument("--roi-pos", default=None,
                     help="start_x,start_y for the ROI (default: sensor-centered). "
                          "The beam's working area isn't necessarily near sensor center "
                          "(e.g. after a physical camera realignment), so this lets the "
                          "window be placed where the beam actually operates, same as "
                          "picking y_start for the OV9281's windowed-crop ROI modes.")
    ap.add_argument("--exposure-us", type=int, default=DEFAULT_EXPOSURE_US)
    ap.add_argument("--gain", type=int, default=DEFAULT_GAIN)
    ap.add_argument("--threshold", type=int, default=DEFAULT_THRESHOLD)
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--dry-run", action="store_true", help="detect only, never touch the Nucleo")
    args = ap.parse_args()

    asi.init(SDK_PATH)
    if asi.get_num_cameras() == 0:
        sys.exit("No ASI cameras found.")
    cam = asi.Camera(0)
    props = cam.get_camera_property()
    cam.set_image_type(asi.ASI_IMG_RAW8)
    cam.set_control_value(asi.ASI_EXPOSURE, args.exposure_us)
    cam.set_control_value(asi.ASI_GAIN, args.gain)
    cam.set_control_value(asi.ASI_BANDWIDTHOVERLOAD, BANDWIDTHOVERLOAD)

    if args.roi:
        w, h = (int(v) for v in args.roi.lower().split("x"))
        if args.roi_pos:
            sx, sy = (int(v) for v in args.roi_pos.split(","))
            cam.set_roi(start_x=sx, start_y=sy, width=w, height=h)
        else:
            cam.set_roi(width=w, height=h)
    whbi = cam.get_roi_format()
    start_x, start_y = cam.get_roi_start_position()
    print(f"Camera: {props['Name']}  ROI {whbi[0]}x{whbi[1]} at ({start_x},{start_y})  "
          f"exposure={args.exposure_us}us gain={args.gain}")

    link = None
    if not args.dry_run:
        try:
            link = NucleoLink()
            print("I2C link to Nucleo: open")
        except Exception as e:
            print(f"WARNING: could not open I2C link ({e}) -- continuing detect-only.")

    cam.start_video_capture()
    n_frames = 0
    n_valid = 0
    send_failures = 0
    capture_errors = 0
    t_start = time.monotonic()
    last_print = t_start

    try:
        while time.monotonic() - t_start < args.duration:
            try:
                frame = cam.capture_video_frame(timeout=2000)
            except asi.ZWO_Error as e:
                # A transient USB capture timeout -- already documented as a
                # real, occasional occurrence for this camera (see
                # led_timing_histogram_test_asi.py's handling of the same
                # exception). Log and keep streaming rather than crashing the
                # whole session over one dropped frame.
                capture_errors += 1
                print(f"WARNING: capture error ({e}) -- {capture_errors} so far, retrying")
                continue
            n_frames += 1
            cx, cy, valid = find_beam_centroid(frame, args.threshold)
            # Report in full-sensor-equivalent coordinates, same convention
            # as the Pi-camera streamer, so a downstream consumer doesn't
            # need to know which ROI window produced a given sample.
            abs_x = start_x + cx
            abs_y = start_y + cy

            if valid:
                n_valid += 1

            if link is not None:
                try:
                    link.send_position(abs_x, abs_y, valid=valid)
                except Exception as e:
                    send_failures += 1
                    print(f"WARNING: I2C send to Nucleo failed ({e}) -- {send_failures} so far")

            now = time.monotonic()
            if now - last_print > 1.0:
                rate = n_frames / (now - t_start)
                print(f"  frames={n_frames}  valid={n_valid}  rate={rate:.1f}/s  "
                      f"last=({abs_x:.1f},{abs_y:.1f}) valid={valid}")
                last_print = now
    finally:
        cam.stop_video_capture()
        cam.close()

    elapsed = time.monotonic() - t_start
    print(f"\nDone: {n_frames} frames in {elapsed:.1f}s ({n_frames/elapsed:.1f}/s), "
          f"{n_valid} valid detections, {send_failures} I2C send failures, "
          f"{capture_errors} capture errors.")


if __name__ == "__main__":
    main()
