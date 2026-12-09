import serial, time, sys, re, numpy as np, signal
P="/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066FFF515152827187153930-if01"
x1,y1,x2,y2,step = (int(v) for v in sys.argv[1:6]); out=sys.argv[6]
s=serial.Serial(P,460800,timeout=0.05); time.sleep(0.3); s.reset_input_buffer()
def send(c, wait=0.3):
    s.write((c+"\n").encode()); time.sleep(wait); r=s.read(4000).decode(errors="replace"); return r.strip()
def stop(*a):
    s.write(b"!"); time.sleep(0.3); print("STOP sent", send("get_status")); sys.exit(1)
signal.signal(signal.SIGINT, stop); signal.signal(signal.SIGTERM, stop)
print(send("get_status"))
print(send(f"set_grid_step_size {step}"))
print(send("set_x 2048"), "|", send("set_y 2048"))
print(send("get_status"))
s.write(f"grid_scan {x1} {y1} {x2} {y2}\n".encode())
pts=[]; buf=""; t0=time.time(); done=False
while time.time()-t0 < 600 and not done:
    buf += s.read(4000).decode(errors="replace")
    while "\n" in buf:
        l, buf = buf.split("\n",1); l=l.strip()
        m=re.match(r"SD (\d+) (\d+) (\d+)$", l)
        if m: pts.append(tuple(int(v) for v in m.groups()))
        elif l: print(f"[{time.time()-t0:5.1f}s] {l}")
        if l=="scan_complete": done=True
print(f"{len(pts)} points in {time.time()-t0:.1f}s")
time.sleep(0.2); print("final:", send("get_status"))
a=np.array(pts); np.save(out, a)
if len(a):
    i=a[:,0].argmax(); print("peak adc", a[i,0], "at x", a[i,1], "y", a[i,2], "| median", np.median(a[:,0]), "| n>=4095:", (a[:,0]>=4095).sum())
