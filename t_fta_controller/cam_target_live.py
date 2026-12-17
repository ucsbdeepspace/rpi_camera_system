#!/usr/bin/env python3
"""Live ASI290 crop for re-centring the TX coupling spot by moving a mount: shows the
spot's centroid (green) and a target (red cross), with the px offset to go. TX is not
touched. Exposure auto-adjusts down to 32 us; a saturated centroid is fine for steering.

    python3 t_fta_controller/cam_target_live.py TX TY [--half 150] [--zoom 2] [--secs 1800]
"""
import argparse, os, time, numpy as np, cv2, zwoasi as asi
ap = argparse.ArgumentParser(); ap.add_argument("tx", type=float); ap.add_argument("ty", type=float)
ap.add_argument("--half", type=int, default=150); ap.add_argument("--zoom", type=int, default=2)
ap.add_argument("--secs", type=float, default=1800); a = ap.parse_args()
os.environ.setdefault("DISPLAY", ":0")
asi.init("/usr/local/lib/libASICamera2.so"); cam = asi.Camera(0)
cam.set_image_type(asi.ASI_IMG_RAW16); cam.set_control_value(asi.ASI_GAIN, 0)
cam.set_control_value(asi.ASI_BANDWIDTHOVERLOAD, 80); exp = 32
cam.set_control_value(asi.ASI_EXPOSURE, exp); cam.start_video_capture()
W = "camera target (q quits)"; cv2.namedWindow(W, cv2.WINDOW_AUTOSIZE)
t_end = time.time() + a.secs
try:
    while time.time() < t_end:
        try: f = cam.capture_video_frame(timeout=1000).astype(float)
        except Exception: continue
        bg = np.median(f); g = cv2.GaussianBlur(f - bg, (0, 0), 6)
        m = g > 0.3 * g.max(); ys, xs = np.nonzero(m); w = g[m]
        cx, cy = (xs * w).sum() / w.sum(), (ys * w).sum() / w.sum()
        x0, y0 = int(a.tx - a.half), int(a.ty - a.half)
        x0 = min(max(0, x0), f.shape[1] - 2 * a.half); y0 = min(max(0, y0), f.shape[0] - 2 * a.half)
        crop = f[y0:y0 + 2 * a.half, x0:x0 + 2 * a.half]
        img = cv2.cvtColor(np.clip(crop / 256, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
        img = cv2.resize(img, None, fx=a.zoom, fy=a.zoom, interpolation=cv2.INTER_NEAREST)
        P = lambda X, Y: (int((X - x0) * a.zoom), int((Y - y0) * a.zoom))
        cv2.drawMarker(img, P(a.tx, a.ty), (0, 0, 255), cv2.MARKER_CROSS, 60, 2)
        cv2.drawMarker(img, P(cx, cy), (0, 255, 0), cv2.MARKER_TILTED_CROSS, 30, 2)
        pad = np.zeros((80, img.shape[1], 3), np.uint8); dx, dy = a.tx - cx, a.ty - cy
        cv2.putText(pad, "spot %.1f, %.1f" % (cx, cy), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.putText(pad, "to target: %+.1f px right, %+.1f px down" % (dx, dy), (10, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 255, 0) if np.hypot(dx, dy) < 3 else (255, 255, 255), 2)
        cv2.imshow(W, np.vstack([pad, img]))
        if (cv2.waitKey(1) & 0xFF) == ord('q') or cv2.getWindowProperty(W, cv2.WND_PROP_VISIBLE) < 1: break
finally:
    cam.stop_video_capture(); cam.close()
