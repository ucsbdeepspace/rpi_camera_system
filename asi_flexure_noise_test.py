#!/usr/bin/env python3
"""
Flexure step-response + static-noise characterization on the ZWO ASI290MM
Mini, following a specific protocol given by the user (2026-11-25):

  1. 96x72 ROI around the spot (~960fps class), exposure <=0.9ms, low gain.
     Optical power (via an attenuator in front of the source -- "the Rock")
     is adjusted BY HAND until the spot's peak sits at 50-80% of full scale
     (RAW8 => target raw peak ~128-204). This script can't drive the
     attenuator itself -- `--monitor-peak` just prints a live peak readout
     so the adjustment can be done by eye while watching this output.
  2. Every frame is dark-subtracted before computing its centroid (`--dark`
     captures/saves a dark frame; the beam must be physically blocked for
     this step, confirmed interactively).
  3. `--flexure-step`: steps dac_y and dac_x by +-10 counts (open-loop,
     amp-gated, same safety convention as every other fta_*.py script in
     this repo) and reports measured px/count against the user's own
     expected values (0.90 px/count dac_y->cx, 0.73 px/count dac_x->cy).
  4. `--hold`: holds the flexure fixed for 60s, records the dark-subtracted
     centroid at full frame rate, then reports RMS and a power spectrum,
     converted to physical units via the user-supplied 2.63 um/px and
     1.31 urad/um (pixel -> local displacement -> array pointing angle).

`--locate` is a convenience step (not part of the stated protocol) to find
the spot's current absolute position before picking the 96x72 window --
the beam drifts between sessions and there is no auto-centering ROI logic
on this camera yet (unlike the Pi CSI cameras' camera_view_tool.py).

Usage:
  python3 asi_flexure_noise_test.py locate
  python3 asi_flexure_noise_test.py monitor-peak --roi-pos X,Y
  python3 asi_flexure_noise_test.py dark --roi-pos X,Y --out darks/dark_96x72.npy
  python3 asi_flexure_noise_test.py flexure-step --roi-pos X,Y --dark darks/dark_96x72.npy
  python3 asi_flexure_noise_test.py hold --roi-pos X,Y --dark darks/dark_96x72.npy
"""
import argparse
import re
import sys
import time

import numpy as np
import zwoasi as asi

SDK_PATH = "/usr/local/lib/libASICamera2.so"
FTA_BAUD = 460800
DAC_MIN, DAC_MAX = 95, 4000
DAC_IDLE = 95

ROI_W, ROI_H = 96, 72
DEFAULT_EXPOSURE_US = 900          # user's own "<=0.9ms" ceiling
DEFAULT_GAIN = 50                  # "low gain" -- brightness is meant to be
                                    # set via the attenuator, not gain
BANDWIDTHOVERLOAD = 94             # established value, LED-timing sweep
MIN_BLOB_PIXELS = 5

MICRONS_PER_PIXEL = 2.63           # given directly by the user this session
URAD_PER_MICRON = 1.31             # given directly by the user this session

EXPECTED_PX_PER_COUNT_DAC_Y = 0.90  # dac_y -> cx, user's own stated expectation
EXPECTED_PX_PER_COUNT_DAC_X = 0.73  # dac_x -> cy


# --------------------------------------------------------------------------
# Camera helpers
# --------------------------------------------------------------------------

def open_camera(exposure_us, gain, roi_w, roi_h, start_x=None, start_y=None):
    asi.init(SDK_PATH)
    if asi.get_num_cameras() == 0:
        sys.exit("No ASI cameras found.")
    cam = asi.Camera(0)
    cam.set_image_type(asi.ASI_IMG_RAW8)
    cam.set_control_value(asi.ASI_EXPOSURE, exposure_us)
    cam.set_control_value(asi.ASI_GAIN, gain)
    cam.set_control_value(asi.ASI_BANDWIDTHOVERLOAD, BANDWIDTHOVERLOAD)
    if start_x is not None:
        cam.set_roi(start_x=start_x, start_y=start_y, width=roi_w, height=roi_h)
    else:
        cam.set_roi(width=roi_w, height=roi_h)
    w, h, _, _ = cam.get_roi_format()
    sx, sy = cam.get_roi_start_position()
    print(f"Camera: ZWO ASI290MM Mini  ROI {w}x{h} at ({sx},{sy})  "
          f"exposure={exposure_us}us gain={gain}")
    return cam, sx, sy


def find_centroid(frame: np.ndarray, threshold: int):
    mask = frame > threshold
    n = int(mask.sum())
    if n < MIN_BLOB_PIXELS:
        return 0.0, 0.0, False
    ys, xs = np.nonzero(mask)
    weights = frame[ys, xs].astype(np.float64)
    cx = float(np.sum(xs * weights) / np.sum(weights))
    cy = float(np.sum(ys * weights) / np.sum(weights))
    return cx, cy, True


# --------------------------------------------------------------------------
# Nucleo (VCP) helpers -- same paced-write/retry convention as every other
# fta_*.py script in this repo (see CLAUDE.md's many documented reasons a
# single-burst write loses bytes under load).
# --------------------------------------------------------------------------

REPLY_RE = re.compile(r"^(OK|ERR|STATUS|WARN)\b")
STATUS_RE = re.compile(
    r"mode=(\S+) amp=(\d) estop=(\d) dac_x=(-?\d+) dac_y=(-?\d+)")


def find_fta_port():
    import serial.tools.list_ports
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x0483 or "STLink" in (p.description or "") or "ST-Link" in (p.description or ""):
            return p.device
    return None


def send_command(ser, cmd, char_delay=0.02, reply_timeout=0.5, retries=3):
    for _ in range(retries):
        ser.reset_input_buffer()
        for ch in cmd + "\n":
            ser.write(ch.encode("ascii"))
            time.sleep(char_delay)
        deadline = time.monotonic() + reply_timeout
        while time.monotonic() < deadline:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode(errors="replace").strip()
            if REPLY_RE.match(line):
                return line
    return None


def get_dac_status(ser, retries=5):
    for _ in range(retries):
        reply = send_command(ser, "get_status", retries=1)
        if reply is None:
            continue
        m = STATUS_RE.search(reply)
        if m:
            return {"mode": m.group(1), "amp": int(m.group(2)), "estop": int(m.group(3)),
                    "dac_x": int(m.group(4)), "dac_y": int(m.group(5))}
    raise RuntimeError("get_status: no clean reply after retries")


def open_fta(port=None):
    import serial
    port = port or find_fta_port()
    if port is None:
        sys.exit("No ST-Link serial port found.")
    ser = serial.Serial(port, FTA_BAUD, timeout=0.2)
    time.sleep(1.5)
    ser.reset_input_buffer()
    send_command(ser, "clear_estop")
    send_command(ser, "set_mode open_loop")
    return ser


def fta_safe_idle(ser):
    """Best-effort, matches this repo's emergency_cleanup convention --
    bare '!' first (fast, ISR-level, no reply needed), then a small
    retry budget for everything else."""
    try:
        ser.write(b"!")
    except Exception:
        pass
    for cmd in ("clear_estop", "set_mode open_loop", f"set_x {DAC_IDLE}",
                f"set_y {DAC_IDLE}", "amp_disable"):
        try:
            send_command(ser, cmd, retries=2, reply_timeout=0.3)
        except Exception:
            pass


def safe_capture(cam, timeout=2000, max_attempts=5):
    """Transient USB capture timeouts on this camera are a real, already-
    documented occasional occurrence (see led_timing_histogram_test_asi.py
    and beam_position_streamer_asi.py), not hypothetical -- hit live on
    the very first frame of the first watch-mode run this session.
    Retries a few times instead of letting one dropped frame crash
    whatever long-running capture loop is using it."""
    last_exc = None
    for _ in range(max_attempts):
        try:
            return cam.capture_video_frame(timeout=timeout)
        except asi.ZWO_Error as e:
            last_exc = e
            continue
    raise last_exc


_warned_shape_mismatch = False


def capture_dark_subtracted(cam, dark, threshold):
    global _warned_shape_mismatch
    frame = safe_capture(cam).astype(np.int16)
    if dark is not None and dark.shape == frame.shape:
        frame = np.clip(frame - dark, 0, 255).astype(np.uint8)
    else:
        if dark is not None and dark.shape != frame.shape and not _warned_shape_mismatch:
            print(f"WARNING: dark frame shape {dark.shape} != capture shape {frame.shape} "
                  f"(different ROI size) -- skipping dark subtraction for the rest of this run.")
            _warned_shape_mismatch = True
        frame = frame.astype(np.uint8)
    return find_centroid(frame, threshold)


# --------------------------------------------------------------------------
# Modes
# --------------------------------------------------------------------------

def mode_locate(args):
    """Wide low-res scan to find the spot's current absolute position,
    so a tight 96x72 window can be centered on it. Not part of the
    user's stated protocol -- a prerequisite for choosing --roi-pos."""
    cam, sx, sy = open_camera(2000, 100, 640, 480)
    cam.start_video_capture()
    try:
        best = None
        for _ in range(20):
            frame = safe_capture(cam)
            peak = int(frame.max())
            if best is None or peak > best[0]:
                ys, xs = np.unravel_index(np.argmax(frame), frame.shape)
                best = (peak, sx + int(xs), sy + int(ys))
        print(f"Brightest frame: peak={best[0]} at absolute ({best[1]}, {best[2]})")
        print(f"Suggested 96x72 window: --roi-pos {best[1]-48},{best[2]-36}")
    finally:
        cam.stop_video_capture()
        cam.close()


def mode_monitor_peak(args):
    """Live peak readout at the real 96x72/exposure/gain settings, for
    manually tuning the attenuator until peak sits in 50-80% of full
    scale (RAW8 => ~128-204). Terminal-only -- printed through this tool
    call's own captured output, which only reaches the user once the
    whole bounded run finishes. Not useful for watching live while
    adjusting by hand in real time; see `watch` for that."""
    sx, sy = (int(v) for v in args.roi_pos.split(","))
    cam, sx, sy = open_camera(args.exposure_us, args.gain, ROI_W, ROI_H, sx, sy)
    cam.start_video_capture()
    print("Target: raw peak 128-204 (50-80% of 255). Ctrl-C to stop.")
    try:
        while True:
            frame = safe_capture(cam)
            peak = int(frame.max())
            frac = peak / 255.0 * 100
            flag = "OK" if 128 <= peak <= 204 else ("LOW" if peak < 128 else "HIGH/clipping risk")
            print(f"peak={peak:3d} ({frac:5.1f}% of full scale)  {flag}", end="\r")
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
    finally:
        cam.stop_video_capture()
        cam.close()


def mode_watch(args):
    """Live GUI window (real desktop, cv2.imshow) with the frame scaled
    up for visibility and the current peak value overlaid as a large,
    color-coded readout -- GREEN in the 128-204 target band, YELLOW
    below it, RED above it (clipping). Meant to be watched directly on
    the Pi's own screen while physically turning the attenuator (or, with
    --width/--height set wide, while cleaning/aligning optics and
    checking the spot's actual SHAPE) -- unlike `monitor-peak` (terminal
    printout only reaches the controlling agent/script's own captured
    output, not useful for real-time hands-on adjustment).

    The displayed image is contrast-stretched per frame (subtract a
    crude background estimate, normalize to the frame's own current
    peak) rather than shown as raw 8-bit counts -- at the real test's
    low gain/short exposure, a faint fringe/streak structure (found
    2026-11-25 -- the spot did NOT look like a clean focused blob, see
    CLAUDE.md) would otherwise wash out to near-invisible next to a
    bright core. This stretch is for visibility only, never used for any
    quantitative measurement.

    Press 'q' in the window to quit."""
    import cv2
    sx, sy = (int(v) for v in args.roi_pos.split(","))
    w = args.width if args.width else ROI_W
    h = args.height if args.height else ROI_H
    cam, sx, sy = open_camera(args.exposure_us, args.gain, w, h, sx, sy)
    cam.start_video_capture()
    scale = args.scale
    win = "ASI290MM live view -- adjust/clean, 'q' to quit"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    try:
        while True:
            frame = safe_capture(cam)
            peak = int(frame.max())

            bg = float(np.percentile(frame, 5))
            stretched = np.clip(frame.astype(np.float32) - bg, 0, None)
            denom = max(float(stretched.max()), 1.0)
            stretched = (stretched / denom * 255).astype(np.uint8)

            disp = cv2.resize(stretched, (stretched.shape[1] * scale, stretched.shape[0] * scale),
                               interpolation=cv2.INTER_NEAREST)
            disp = cv2.applyColorMap(disp, cv2.COLORMAP_INFERNO)

            if 128 <= peak <= 204:
                color = (0, 220, 0)
                status = "IN RANGE"
            elif peak < 128:
                color = (0, 220, 220)
                status = "TOO LOW -- raise power"
            else:
                color = (0, 0, 255)
                status = "TOO HIGH -- clipping" if peak >= 255 else "TOO HIGH -- back off"

            bar_h = 70
            canvas = np.zeros((disp.shape[0] + bar_h, disp.shape[1], 3), dtype=np.uint8)
            canvas[bar_h:, :, :] = disp
            cv2.rectangle(canvas, (0, 0), (canvas.shape[1], bar_h), color, -1)
            cv2.putText(canvas, f"peak={peak:3d} ({peak/255*100:4.1f}%)  target 128-204  "
                        f"(display contrast-stretched for visibility)",
                        (8, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA)
            cv2.putText(canvas, status, (8, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 0, 0), 2, cv2.LINE_AA)
            cv2.imshow(win, canvas)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        cv2.destroyAllWindows()
        cam.stop_video_capture()
        cam.close()


def mode_dark(args):
    sx, sy = (int(v) for v in args.roi_pos.split(","))
    cam, sx, sy = open_camera(args.exposure_us, args.gain, ROI_W, ROI_H, sx, sy)
    input("Block the beam now (attenuator closed / source off), then press Enter...")
    cam.start_video_capture()
    try:
        frames = []
        for _ in range(args.n_frames):
            frames.append(safe_capture(cam).astype(np.float64))
        dark = np.mean(frames, axis=0)
        np.save(args.out, dark)
        print(f"Dark frame ({args.n_frames} averaged): mean={dark.mean():.2f} "
              f"max={dark.max():.2f} -> saved to {args.out}")
    finally:
        cam.stop_video_capture()
        cam.close()
    print("Unblock the beam before continuing to flexure-step/hold.")


def mode_flexure_step(args):
    sx, sy = (int(v) for v in args.roi_pos.split(","))
    dark = np.load(args.dark) if args.dark else None
    if dark is None:
        print("WARNING: no --dark frame given -- centroids will NOT be dark-subtracted.")

    w = args.width if args.width else ROI_W
    h = args.height if args.height else ROI_H
    cam, sx, sy = open_camera(args.exposure_us, args.gain, w, h, sx, sy)
    cam.start_video_capture()
    ser = open_fta(args.port)

    def settle_centroid(n=30):
        pts = [capture_dark_subtracted(cam, dark, args.threshold) for _ in range(n)]
        pts = [(cx, cy) for cx, cy, v in pts if v]
        if len(pts) < n // 2:
            return None
        arr = np.array(pts)
        return float(arr[:, 0].mean()), float(arr[:, 1].mean())

    try:
        st = get_dac_status(ser)
        base_x, base_y = st["dac_x"], st["dac_y"]
        if base_x == DAC_IDLE and base_y == DAC_IDLE:
            # Bipolar-amp convention established throughout this project:
            # 95/95 is only safe with the amp OFF -- with the amp enabled,
            # both axes must sit at the true zero-output midpoint (2048),
            # never left at the floor on one axis while driving the other.
            base_x = base_y = 2048
            send_command(ser, f"set_x {base_x}")
            send_command(ser, f"set_y {base_y}")
        print(f"Base position: dac_x={base_x} dac_y={base_y}")
        send_command(ser, "amp_enable")
        time.sleep(0.3)

        results = {}
        for axis, base_other, expected in (
                ("y", base_x, EXPECTED_PX_PER_COUNT_DAC_Y),
                ("x", base_y, EXPECTED_PX_PER_COUNT_DAC_X)):
            base_val = base_y if axis == "y" else base_x
            print(f"\n--- stepping dac_{axis} +-{args.step} counts around {base_val} ---")
            readings = {}
            for delta in (0, args.step, 0, -args.step, 0):
                target = base_val + delta
                send_command(ser, f"set_{axis} {target}")
                time.sleep(0.25)
                c = settle_centroid()
                if c is None:
                    print(f"  dac_{axis}={target}: lost the beam (not enough confident samples)")
                    continue
                cx, cy = c
                readings.setdefault(delta, []).append((cx, cy))
                print(f"  dac_{axis}={target:5d}  cx={cx:7.2f}  cy={cy:7.2f}")
            # restore base before measuring the other axis
            send_command(ser, f"set_{axis} {base_val}")
            time.sleep(0.25)

            if args.step in readings and -args.step in readings:
                cx_p, cy_p = readings[args.step][-1]
                cx_m, cy_m = readings[-args.step][-1]
                d_cx = (cx_p - cx_m) / (2 * args.step)
                d_cy = (cy_p - cy_m) / (2 * args.step)
                driven = d_cx if axis == "y" else d_cy
                cross = d_cy if axis == "y" else d_cx
                print(f"  measured: {abs(driven):.3f} px/count on the driven axis "
                      f"(expected {expected}), {abs(cross):.3f} px/count cross-coupling")
                results[axis] = {"driven_px_per_count": driven, "cross_px_per_count": cross}

        print("\nSummary:")
        for axis, expected in (("y", EXPECTED_PX_PER_COUNT_DAC_Y), ("x", EXPECTED_PX_PER_COUNT_DAC_X)):
            if axis in results:
                meas = abs(results[axis]["driven_px_per_count"])
                pct = 100 * (meas - expected) / expected
                print(f"  dac_{axis}: measured {meas:.3f} px/count vs expected {expected} "
                      f"({pct:+.1f}%)")
    finally:
        fta_safe_idle(ser)
        ser.close()
        cam.stop_video_capture()
        cam.close()


def mode_hold(args):
    sx, sy = (int(v) for v in args.roi_pos.split(","))
    dark = np.load(args.dark) if args.dark else None
    if dark is None:
        print("WARNING: no --dark frame given -- centroids will NOT be dark-subtracted.")

    cam, sx, sy = open_camera(args.exposure_us, args.gain, ROI_W, ROI_H, sx, sy)
    cam.start_video_capture()
    ser = open_fta(args.port) if not args.no_fta else None

    try:
        if ser is not None:
            st = get_dac_status(ser)
            if st["dac_x"] == DAC_IDLE and st["dac_y"] == DAC_IDLE:
                send_command(ser, "set_x 2048")
                send_command(ser, "set_y 2048")
            send_command(ser, "amp_enable")
            # A cold jump from idle (95,95) to (2048,2048) + energizing the
            # amp has a real multi-second mechanical settling transient --
            # confirmed live 2026-11-25 (a 60s hold's own plot showed cy
            # spike to ~60um at t=0, decaying to the real noise floor only
            # by ~t=8-10s). Previously only waited 0.3s here, which baked
            # that transient straight into the "static noise" RMS/spectrum
            # instead of recording genuine steady-state behavior.
            if args.settle_s > 0:
                print(f"Settling for {args.settle_s:.1f}s before recording...")
                time.sleep(args.settle_s)
            else:
                time.sleep(0.3)
            print(f"Holding flexure fixed at current position for {args.duration:.0f}s "
                  f"(open-loop, no corrections).")
        else:
            print(f"Recording for {args.duration:.0f}s (--no-fta: flexure not touched at all).")

        # Flush the camera's internal frame queue before trusting any
        # capture as "live." At ~950fps, a settle_s=12 sleep lets >11000
        # frames pile up unread -- the SDK hands back whatever's at the
        # front of that queue, which is a frame from ~settle_s ago (i.e.
        # from right when the DAC jump/amp-enable transient was actually
        # happening), not a current one. Confirmed live 2026-11-25: with
        # only this flush missing, a 60s hold still showed a single real
        # spike in the first ~1ms of "recorded" time (2 of 57212 samples)
        # matching this exactly -- small enough to not affect the RMS at
        # this sample count, but a real, fixable artifact, not noise.
        for _ in range(30):
            try:
                safe_capture(cam, max_attempts=1)
            except asi.ZWO_Error:
                break

        cx_list, cy_list, t_list = [], [], []
        n_frames = 0
        n_valid = 0
        t0 = time.monotonic()
        while time.monotonic() - t0 < args.duration:
            cx, cy, valid = capture_dark_subtracted(cam, dark, args.threshold)
            n_frames += 1
            if valid:
                n_valid += 1
                cx_list.append(cx)
                cy_list.append(cy)
                t_list.append(time.monotonic() - t0)

        elapsed = time.monotonic() - t0
        rate = n_frames / elapsed
        print(f"\nCaptured {n_frames} frames in {elapsed:.1f}s ({rate:.1f}fps), "
              f"{n_valid} confident ({100*n_valid/max(n_frames,1):.1f}%).")

        if n_valid < 10:
            print("Not enough confident samples to analyze.")
            return

        cx_arr = np.array(cx_list)
        cy_arr = np.array(cy_list)
        t_arr = np.array(t_list)

        um = MICRONS_PER_PIXEL
        urad = URAD_PER_MICRON

        cx_rms_px = float(np.std(cx_arr))
        cy_rms_px = float(np.std(cy_arr))
        cx_rms_um = cx_rms_px * um
        cy_rms_um = cy_rms_px * um
        cx_rms_urad = cx_rms_um * urad
        cy_rms_urad = cy_rms_um * urad
        total_rms_urad = float(np.hypot(cx_rms_urad, cy_rms_urad))

        print(f"\ncx: mean={cx_arr.mean():.3f}px  RMS={cx_rms_px:.4f}px "
              f"({cx_rms_um:.4f}um, {cx_rms_urad:.4f}urad)")
        print(f"cy: mean={cy_arr.mean():.3f}px  RMS={cy_rms_px:.4f}px "
              f"({cy_rms_um:.4f}um, {cy_rms_urad:.4f}urad)")
        print(f"combined pointing RMS: {total_rms_urad:.4f}urad")

        # Resample onto a uniform grid for a clean FFT (real sample times
        # are mildly irregular -- camera capture isn't a hardware-timed
        # clock here) -- linear interpolation is fine well below fs/2 at
        # this frame rate, same approach this project's other spectrum
        # checks already use (see CLAUDE.md's "buzz FFT" entry).
        fs = len(t_arr) / t_arr[-1]
        t_uniform = np.arange(0, t_arr[-1], 1.0 / fs)
        cx_uniform = np.interp(t_uniform, t_arr, cx_arr - cx_arr.mean())
        cy_uniform = np.interp(t_uniform, t_arr, cy_arr - cy_arr.mean())

        freqs = np.fft.rfftfreq(len(t_uniform), d=1.0 / fs)
        cx_fft = np.abs(np.fft.rfft(cx_uniform)) * um * urad / len(t_uniform)
        cy_fft = np.abs(np.fft.rfft(cy_uniform)) * um * urad / len(t_uniform)

        ts_str = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        out_path = args.out or f"results/asi_flexure_hold_{ts_str}.npz"
        np.savez(out_path, t=t_arr, cx=cx_arr, cy=cy_arr, freqs=freqs,
                 cx_fft=cx_fft, cy_fft=cy_fft, um_per_px=um, urad_per_um=urad,
                 fs=fs, n_frames=n_frames, n_valid=n_valid)
        print(f"Saved raw data + spectrum to {out_path}")

        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, axes = plt.subplots(3, 1, figsize=(9, 8), dpi=150)
            axes[0].plot(t_arr, (cx_arr - cx_arr.mean()) * um, label="cx", lw=0.8)
            axes[0].plot(t_arr, (cy_arr - cy_arr.mean()) * um, label="cy", lw=0.8)
            axes[0].set_xlabel("time (s)")
            axes[0].set_ylabel("displacement (um)")
            axes[0].legend(fontsize=8)
            axes[0].set_title(f"Static hold, {args.duration:.0f}s, fs~{fs:.0f}Hz -- "
                               f"RMS cx={cx_rms_urad:.3f}urad cy={cy_rms_urad:.3f}urad")
            axes[1].loglog(freqs[1:], cx_fft[1:], label="cx", lw=0.8)
            axes[1].loglog(freqs[1:], cy_fft[1:], label="cy", lw=0.8)
            axes[1].set_xlabel("frequency (Hz)")
            axes[1].set_ylabel("amplitude (urad)")
            axes[1].legend(fontsize=8)
            axes[1].set_title("Amplitude spectrum (array-pointing units)")
            axes[2].hist((cx_arr - cx_arr.mean()) * um * urad, bins=40, alpha=0.6, label="cx")
            axes[2].hist((cy_arr - cy_arr.mean()) * um * urad, bins=40, alpha=0.6, label="cy")
            axes[2].set_xlabel("pointing deviation (urad)")
            axes[2].legend(fontsize=8)
            fig.tight_layout()
            png_path = out_path.rsplit(".", 1)[0] + ".png"
            fig.savefig(png_path)
            print(f"Saved plot to {png_path}")
        except Exception as e:
            print(f"(plot generation skipped: {e})")
    finally:
        if ser is not None:
            fta_safe_idle(ser)
            ser.close()
        cam.stop_video_capture()
        cam.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                      formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="mode", required=True)

    p_locate = sub.add_parser("locate")

    p_mon = sub.add_parser("monitor-peak")
    p_mon.add_argument("--roi-pos", required=True)
    p_mon.add_argument("--exposure-us", type=int, default=DEFAULT_EXPOSURE_US)
    p_mon.add_argument("--gain", type=int, default=DEFAULT_GAIN)

    p_watch = sub.add_parser("watch")
    p_watch.add_argument("--roi-pos", required=True)
    p_watch.add_argument("--exposure-us", type=int, default=DEFAULT_EXPOSURE_US)
    p_watch.add_argument("--gain", type=int, default=DEFAULT_GAIN)
    p_watch.add_argument("--scale", type=int, default=6, help="display upscale factor")
    p_watch.add_argument("--width", type=int, default=None,
                          help="override window width (default 96) -- use a wider view "
                               "to see the spot's full shape while cleaning/aligning optics")
    p_watch.add_argument("--height", type=int, default=None, help="override window height (default 72)")

    p_dark = sub.add_parser("dark")
    p_dark.add_argument("--roi-pos", required=True)
    p_dark.add_argument("--exposure-us", type=int, default=DEFAULT_EXPOSURE_US)
    p_dark.add_argument("--gain", type=int, default=DEFAULT_GAIN)
    p_dark.add_argument("--n-frames", type=int, default=200)
    p_dark.add_argument("--out", default="darks/dark_96x72.npy")

    p_step = sub.add_parser("flexure-step")
    p_step.add_argument("--roi-pos", required=True)
    p_step.add_argument("--exposure-us", type=int, default=DEFAULT_EXPOSURE_US)
    p_step.add_argument("--gain", type=int, default=DEFAULT_GAIN)
    p_step.add_argument("--dark", default=None)
    p_step.add_argument("--threshold", type=int, default=30)
    p_step.add_argument("--step", type=int, default=10)
    p_step.add_argument("--port", default=None)
    p_step.add_argument("--width", type=int, default=None,
                         help="override window width (default 96) -- widen temporarily to "
                              "avoid edge-clipping an axis whose extent exceeds the window")
    p_step.add_argument("--height", type=int, default=None, help="override window height (default 72)")

    p_hold = sub.add_parser("hold")
    p_hold.add_argument("--roi-pos", required=True)
    p_hold.add_argument("--exposure-us", type=int, default=DEFAULT_EXPOSURE_US)
    p_hold.add_argument("--gain", type=int, default=DEFAULT_GAIN)
    p_hold.add_argument("--dark", default=None)
    p_hold.add_argument("--threshold", type=int, default=30)
    p_hold.add_argument("--duration", type=float, default=60.0)
    p_hold.add_argument("--settle-s", type=float, default=12.0,
                         help="wait this long after amp_enable/DAC jump before recording -- "
                              "a cold jump from idle has a real multi-second mechanical "
                              "settling transient (confirmed 2026-11-25), default gives "
                              "margin over the observed ~8-10s")
    p_hold.add_argument("--port", default=None)
    p_hold.add_argument("--no-fta", action="store_true",
                         help="don't touch the Nucleo at all -- just record whatever "
                              "position the flexure is already sitting at")
    p_hold.add_argument("--out", default=None)

    args = parser.parse_args()
    {
        "locate": mode_locate,
        "monitor-peak": mode_monitor_peak,
        "watch": mode_watch,
        "dark": mode_dark,
        "flexure-step": mode_flexure_step,
        "hold": mode_hold,
    }[args.mode](args)


if __name__ == "__main__":
    main()
