import sys, time, numpy as np, serial
sys.path.insert(0, '/home/pi/fta_camera_timing/t_fta_controller')
from acquire_track import TLink, T_PORT, BAUD, ramp, lockin_setup
from types import SimpleNamespace
ts = serial.Serial(T_PORT, BAUD, timeout=0.002); time.sleep(0.3); ts.reset_input_buffer(); t = TLink(ts)
rows = []
try:
    st = t.status(); print("T", st)
    if st is None or st[3]: raise SystemExit("T not idle")
    t.cmd("set_x 2048"); t.cmd("set_y 2048"); t.cmd("amp_enable", 0.3)
    lockin_setup(t, SimpleNamespace(fd=200, a=5, n=8, phi=0, beta=0.1, kp=0, ki=0, kd=0, max_delta=10, grad_thresh=0))
    t.cmd("set_x 2048", 0.01); t.cmd("set_y 2048", 0.01); t.send("dither_start"); list(t.lines(0.5))
    print("sweeping", flush=True); t0 = time.time()
    for x in list(range(2048, 899, -5)) + list(range(900, 2049, 5)):
        t.send("set_x %d" % x)
        for ln in t.lines(0.1):
            if ln.startswith("dd,"):
                f = ln.split(","); rows.append((time.time() - t0, x, float(f[4]), float(f[9])))
        if x % 100 == 0: print("x cmd %4d  lock-in centre %s  pd %s" % (x, rows[-1][2] if rows else "-", rows[-1][3] if rows else "-"), flush=True)
finally:
    t.estop(); t.cmd("stop", 0.1); t.cmd("set_roi 95 95 4000 4000", 0.05)
    st = t.status()
    if st: ramp(t, st[1], st[2], 2048, 2048)
    t.cmd("amp_disable", 0.1); print("cleanup T", t.status())
np.save('/tmp/claude-1000/s/366271941347/scratchpad/xsweep3.npy', np.array(rows))
