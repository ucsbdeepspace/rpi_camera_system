#!/usr/bin/env python3
"""Live ASI290 focus view: 4x crop around the spot, auto-exposure (peak 40-85 %), EE50/EE80
radii (px, um at 2.9 um/px) about the centroid, best EE50 so far. q quit, r reset best.
RAW16, gain 0. Does not touch the FTA boards."""
import numpy as np, zwoasi as asi, cv2, time, os
os.environ.setdefault("DISPLAY", ":0")
asi.init("/usr/local/lib/libASICamera2.so"); cam = asi.Camera(0)
cam.set_image_type(asi.ASI_IMG_RAW16); cam.set_control_value(asi.ASI_GAIN, 0)
cam.set_control_value(asi.ASI_BANDWIDTHOVERLOAD, 80)
exp = 310; cam.set_control_value(asi.ASI_EXPOSURE, exp)
cam.start_video_capture()
H = 100; ZOOM = 4; best50 = 1e9; hist = []
W = "Focus live -- q quit, r reset best"
cv2.namedWindow(W, cv2.WINDOW_AUTOSIZE)
while True:
    f = cam.capture_video_frame(timeout=int(exp/1000*2+500)).astype(float)
    bg = np.median(f); g = cv2.GaussianBlur(f, (0, 0), 8)
    y0, x0 = np.unravel_index(np.argmax(g), g.shape)
    y0 = min(max(y0, H), f.shape[0]-H); x0 = min(max(x0, H), f.shape[1]-H)
    sub = f[y0-H:y0+H, x0-H:x0+H] - bg; sub[sub < 0] = 0
    pk = sub.max(); nsat = int((f > 60000).sum())
    # auto exposure: keep peak 40-85% of full scale
    if nsat > 0 or pk > 0.85*65535: exp = max(32, int(exp*0.7)); cam.set_control_value(asi.ASI_EXPOSURE, exp)
    elif pk < 0.4*65535: exp = min(500000, int(exp*1.3)+1); cam.set_control_value(asi.ASI_EXPOSURE, exp)
    yy, xx = np.mgrid[:2*H, :2*H]; tot = sub.sum()
    cy = (sub*yy).sum()/tot; cx = (sub*xx).sum()/tot
    r = np.hypot(xx-cx, yy-cy).ravel(); o = np.argsort(r); cs = np.cumsum(sub.ravel()[o])
    ee50 = r[o][np.searchsorted(cs, .5*tot)]; ee80 = r[o][np.searchsorted(cs, .8*tot)]
    if nsat == 0: best50 = min(best50, ee50)
    disp = np.clip(sub/max(pk, 1)*255, 0, 255).astype(np.uint8)
    disp = cv2.cvtColor(cv2.resize(disp, None, fx=ZOOM, fy=ZOOM, interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)
    c = (int(cx*ZOOM), int(cy*ZOOM))
    cv2.circle(disp, c, int(ee50*ZOOM), (0, 255, 0), 1); cv2.circle(disp, c, int(ee80*ZOOM), (0, 200, 255), 1)
    txt = [f"EE50 r = {ee50:5.1f} px ({ee50*2.9:5.0f} um)   best {best50:5.1f}",
           f"EE80 r = {ee80:5.1f} px ({ee80*2.9:5.0f} um)",
           f"peak {pk/655.35:3.0f}%  exp {exp} us  " + ("SATURATED" if nsat else "")]
    for i, t in enumerate(txt):
        cv2.putText(disp, t, (10, 30+30*i), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255) if (i == 2 and nsat) else (255, 255, 255), 2)
    cv2.imshow(W, disp)
    k = cv2.waitKey(1) & 0xFF
    if k == ord('q') or cv2.getWindowProperty(W, cv2.WND_PROP_VISIBLE) < 1: break
    if k == ord('r'): best50 = 1e9
cam.stop_video_capture(); cam.close(); cv2.destroyAllWindows()
