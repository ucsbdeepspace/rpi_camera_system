#!/usr/bin/env python3
"""
Live preview for the ZWO ASI290MM Mini -- a USB camera (via the zwoasi
Python wrapper + ZWO's own libASICamera2 SDK), NOT one of this project's
Pi CSI cameras (OV9281). Built to physically align the GPIO22 heartbeat
LED (see camera_view_tool.py's HEARTBEAT_LED_PIN) in this camera's field
of view before repeating the LED timing histogram characterization
(led_timing_histogram_test.py) against it instead of the OV9281.

Mono sensor (IMX290-based; confirmed via get_camera_property()'s own
IsColorCam=False) -- no debayering needed, and unlike this project's
OV9281 raw-R8 captures (see camera_preview.py's docstring), zwoasi/
libASICamera2 hand back ready-to-display 8-bit pixel data directly, no
byte-interleaving fix needed either.

Also blinks the GPIO22 LED at a fixed ~1Hz while running -- same pin and
rate as camera_view_tool.py's heartbeat (HEARTBEAT_LED_PIN), so it's
actually blinking while you line it up in frame, not just sitting lit or
dark. Uses GPIOCHIP=0, NOT camera_view_tool.py's hardcoded GPIOCHIP=4 --
confirmed on this boot that gpiochip4 no longer exists at all (`gpiodetect`
now lists the RP1 controller as gpiochip0 instead), so that constant is
stale after a reboot and needs the same fix made there separately.

Controls:
  q      quit
  =/-    increase/decrease exposure (2ms steps)
  ]/[    increase/decrease gain (10 steps)
  s      print current exposure/gain/fps to the terminal

Install:  pip install --break-system-packages zwoasi opencv-python numpy
Requires the ZWO ASI SDK already installed (libASICamera2.so + udev rule
-- see CLAUDE.md for how this was set up on this Pi).
"""

import threading
import time

import cv2
import lgpio
import numpy as np
import zwoasi as asi

SDK_PATH = "/usr/local/lib/libASICamera2.so"
DEFAULT_EXPOSURE_US = 10000  # 10ms -- starting point, tune live with =/-
DEFAULT_GAIN = 150
EXPOSURE_STEP_US = 2000
GAIN_STEP = 10

HEARTBEAT_LED_PIN = 22      # BCM -- same pin as camera_view_tool.py's
                              # heartbeat blink
HEARTBEAT_LED_GPIOCHIP = 0  # the RP1 GPIO controller -- confirmed via
                              # `gpiodetect` on THIS boot, not the stale
                              # GPIOCHIP=4 camera_view_tool.py still has
                              # hardcoded (see module docstring)
HEARTBEAT_BLINK_PERIOD_S = 1.0  # full on+off cycle, matches camera_view_tool.py


def start_heartbeat_led():
    """Blink the LED on HEARTBEAT_LED_PIN at a fixed rate for as long as
    this tool runs, on a background thread -- same mechanism as
    camera_view_tool.py's start_heartbeat_led(), duplicated here rather
    than imported since that module has no __main__ guard and launches
    its own camera/GUI on import. A missing/already-claimed GPIO line is a
    warning, not a crash -- this tool's actual job is the camera preview.
    Returns (gpio handle, thread, stop event), or (None, None, None) on
    failure. Callers MUST join() the thread before closing the gpio handle
    -- the thread's own pin-off write on exit would otherwise race a chip
    already closed by the main thread."""
    try:
        gpio = lgpio.gpiochip_open(HEARTBEAT_LED_GPIOCHIP)
        lgpio.gpio_claim_output(gpio, HEARTBEAT_LED_PIN, 0)
    except lgpio.error as e:
        print(f"WARNING: could not claim GPIO{HEARTBEAT_LED_PIN} on "
              f"gpiochip{HEARTBEAT_LED_GPIOCHIP} for the blink ({e}) -- "
              f"continuing without it.")
        return None, None, None

    stop_event = threading.Event()

    def _blink():
        on_s = HEARTBEAT_BLINK_PERIOD_S / 2
        state = 0
        while not stop_event.wait(on_s):
            state ^= 1
            lgpio.gpio_write(gpio, HEARTBEAT_LED_PIN, state)
        lgpio.gpio_write(gpio, HEARTBEAT_LED_PIN, 0)

    thread = threading.Thread(target=_blink, daemon=True)
    thread.start()
    return gpio, thread, stop_event


FPS_WINDOW = 30  # rolling window for the displayed fps, matches this
                   # project's other preview tools (e.g. roi_live_demo.py)

asi.init(SDK_PATH)

num_cameras = asi.get_num_cameras()
if num_cameras == 0:
    raise SystemExit("No ASI cameras found -- check the USB connection "
                      "and that the udev rule (99-asi.rules) is installed.")

cam = asi.Camera(0)
props = cam.get_camera_property()
print(f"Camera: {props['Name']}  {props['MaxWidth']}x{props['MaxHeight']}  "
      f"mono={not props['IsColorCam']}  bit_depth={props['BitDepth']}")

cam.set_image_type(asi.ASI_IMG_RAW8)
exposure_us = DEFAULT_EXPOSURE_US
gain = DEFAULT_GAIN
cam.set_control_value(asi.ASI_EXPOSURE, exposure_us)
cam.set_control_value(asi.ASI_GAIN, gain)
cam.set_control_value(asi.ASI_BANDWIDTHOVERLOAD, 80)  # conservative USB
                                                          # bandwidth cap,
                                                          # same default
                                                          # zwoasi's own
                                                          # examples use

cam.start_video_capture()

WINDOW_NAME = "ASI290MM Mini -- press q to quit"
cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
cv2.resizeWindow(WINDOW_NAME, props["MaxWidth"] // 2, props["MaxHeight"] // 2)

fps_times = []
heartbeat_gpio, heartbeat_thread, heartbeat_stop = start_heartbeat_led()

print("\nControls: q=quit  =/- exposure  ]/[ gain  s=print status\n")

try:
    while True:
        # The SDK's own suggested timeout: 2x exposure + 500ms, converted
        # from the microsecond exposure value this script tracks to the
        # milliseconds capture_video_frame() expects.
        timeout_ms = int(exposure_us / 1000 * 2 + 500)
        frame = cam.capture_video_frame(timeout=timeout_ms)

        now = time.monotonic()
        fps_times.append(now)
        if len(fps_times) > FPS_WINDOW:
            fps_times.pop(0)
        fps = (len(fps_times) - 1) / (fps_times[-1] - fps_times[0]) if len(fps_times) > 1 else 0.0

        # Normalize for display only -- a dim scene (e.g. this LED in a
        # dark enclosure) can otherwise read as solid black even though
        # real signal is present. Never touches frame itself.
        display = np.empty_like(frame, dtype=np.uint8)
        cv2.normalize(frame, display, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
        display = cv2.cvtColor(display, cv2.COLOR_GRAY2BGR)
        cv2.putText(display, f"{fps:.1f}fps  exp={exposure_us/1000:.1f}ms  gain={gain}",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow(WINDOW_NAME, display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key in (ord('='), ord('+')):
            exposure_us += EXPOSURE_STEP_US
            cam.set_control_value(asi.ASI_EXPOSURE, exposure_us)
        elif key == ord('-'):
            exposure_us = max(100, exposure_us - EXPOSURE_STEP_US)
            cam.set_control_value(asi.ASI_EXPOSURE, exposure_us)
        elif key == ord(']'):
            gain = min(600, gain + GAIN_STEP)
            cam.set_control_value(asi.ASI_GAIN, gain)
        elif key == ord('['):
            gain = max(0, gain - GAIN_STEP)
            cam.set_control_value(asi.ASI_GAIN, gain)
        elif key == ord('s'):
            print(f"exposure={exposure_us}us ({exposure_us/1000:.1f}ms)  gain={gain}  fps={fps:.1f}")

finally:
    cam.stop_video_capture()
    cv2.destroyAllWindows()
    cam.close()
    if heartbeat_stop is not None:
        heartbeat_stop.set()
    if heartbeat_thread is not None:
        heartbeat_thread.join(timeout=HEARTBEAT_BLINK_PERIOD_S)  # let the
                                                                     # blink
                                                                     # thread's
                                                                     # own
                                                                     # pin-off
                                                                     # write
                                                                     # finish
                                                                     # before
                                                                     # the
                                                                     # chip
                                                                     # closes
                                                                     # below
    if heartbeat_gpio is not None:
        lgpio.gpiochip_close(heartbeat_gpio)
