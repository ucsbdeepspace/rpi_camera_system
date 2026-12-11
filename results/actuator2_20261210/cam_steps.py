import sys, time, json, numpy as np, serial, zwoasi as asi, cv2
sys.path.insert(0, '/home/pi/fta_camera_timing/t_fta_controller')
from acquire_track import TLink, T_PORT, BAUD, ramp
asi.init("/usr/local/lib/libASICamera2.so"); cam = asi.Camera(0)
cam.set_image_type(asi.ASI_IMG_RAW16); cam.set_control_value(asi.ASI_GAIN, 0)
cam.set_control_value(asi.ASI_BANDWIDTHOVERLOAD, 80)
exp = [310]
def grab():
    for _ in range(10):
        cam.set_control_value(asi.ASI_EXPOSURE, exp[0])
        f = [cam.capture(initial_sleep=exp[0]/1e6 + 0.05).astype(float) for _ in range(2)][1]
        pk = cv2.GaussianBlur(f, (0, 0), 4).max()
        if (f > 60000).sum() > 0: exp[0] = max(32, int(exp[0] * 0.4)); continue
        if pk < 8000: exp[0] = min(2000000, int(exp[0] * 3)); continue
        break
    bg = np.median(f); g = cv2.GaussianBlur(f - bg, (0, 0), 6)
    y0, x0 = np.unravel_index(np.argmax(g), g.shape)
    m = g > 0.3 * g.max(); ys, xs = np.nonzero(m); w = g[m]
    return dict(x=float((xs*w).sum()/w.sum()), y=float((ys*w).sum()/w.sum()), peak=float(g.max()), exp=exp[0], snr=float(g.max()/max(1,np.std(f[:50,:50]))))
ts = serial.Serial(T_PORT, BAUD, timeout=0.002); time.sleep(0.3); ts.reset_input_buffer(); t = TLink(ts)
out = {}
try:
    st = t.status(); print("T", st)
    if st is None or st[3]: raise SystemExit("T not idle")
    t.cmd("set_x 2048"); t.cmd("set_y 2048"); t.cmd("amp_enable", 0.3)
    x, y = 2048, 2048
    for nm, (tx, ty) in [("c", (2048, 2048)), ("x+300", (2348, 2048)), ("x-300", (1748, 2048)), ("c2", (2048, 2048)),
                         ("y+300", (2048, 2348)), ("y-300", (2048, 1748)), ("c3", (2048, 2048))]:
        ramp(t, x, y, tx, ty, step=5); x, y = tx, ty; time.sleep(0.4)
        out[nm] = grab(); print("%-6s cam (%.1f, %.1f)" % (nm, out[nm]["x"], out[nm]["y"]))
finally:
    t.estop(); t.cmd("stop", 0.1); t.cmd("set_roi 95 95 4000 4000", 0.05)
    st = t.status()
    if st: ramp(t, st[1], st[2], 2048, 2048, step=5)
    t.cmd("amp_disable", 0.1); print("cleanup T", t.status())
cam.close()
json.dump(out, open('/tmp/claude-1000/s/366271941347/scratchpad/cam_steps.json', 'w'), indent=1)
