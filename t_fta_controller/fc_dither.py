import serial, time, sys, re, numpy as np, signal
P="/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066FFF515152827187153930-if01"
xc,yc,dur,out = int(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
fd,a,phi,n,beta,kp,ki,kd,maxd,gth = 200,20,123.0,8,0.1,0.05,0.0,0.0,2,1
for kv in sys.argv[5:]:
    k,v=kv.split("="); globals()[k]=type(globals()[k])(float(v)) if not isinstance(globals()[k],float) else float(v)
s=serial.Serial(P,460800,timeout=0.05); time.sleep(0.3); s.reset_input_buffer()
def send(c, wait=0.03):
    s.write((c+"\n").encode()); time.sleep(wait)
def drain(): return s.read(20000).decode(errors="replace")
def safe_off(*a):
    s.write(b"!"); time.sleep(0.1); send("stop",0.1); send("amp_disable",0.2)
    s.reset_input_buffer(); send("get_status",0.4); print("final:", [l for l in drain().splitlines() if l.startswith("status")])
    if a: sys.exit(1)
signal.signal(signal.SIGINT, safe_off); signal.signal(signal.SIGTERM, safe_off)
for c in [f"set_fd_ {float(fd)}", f"set_a {int(a)}", f"set_n {int(n)}", f"set_phi_deg {float(phi)}", "set_dummy_toggle 0",
          f"set_beta {beta:.6f}", f"set_kp_x {kp}", f"set_kp_y {kp}", f"set_ki_x {ki}", f"set_ki_y {ki}", f"set_kd_x {kd}", f"set_kd_y {kd}",
          f"set_ctrl_u_limit {maxd}", f"set_control_update_mode {4 if kd else (2 if ki else 1)}", f"set_ascent_thresh {int(gth)}",
          f"set_x {xc}", f"set_y {yc}"]:
    send(c)
time.sleep(0.2); print("setup replies:", " | ".join(l for l in drain().splitlines() if l.strip())[:900])
send("get_status",0.3); print(drain().strip())
s.reset_input_buffer(); send("dither_start",0.0)
rows=[]; buf=""; t0=time.time(); other=[]
while time.time()-t0 < dur:
    buf += s.read(8000).decode(errors="replace")
    while "\n" in buf:
        l,buf=buf.split("\n",1); l=l.strip()
        if l.startswith("dd,"):
            p=l.split(",")
            try: rows.append([time.time()-t0]+[float(v) for v in p[1:11]])
            except ValueError: pass
        elif l: other.append(l)
safe_off()
r=np.array(rows); np.save(out, r)
print("non-dd lines:", other[:6])
print(f"{len(r)} dd rows")
if len(r):
    # cols: t, seq, now_us, dt_us, xc, yc, s, A, B, mean, rms
    for i in range(0, len(r), max(1,len(r)//12)):
        t,seq,_,dt,x,y,sv,A,B,m,rms=r[i]; print(f"t={t:5.1f}s xc={x:6.0f} yc={y:6.0f} s={sv:5.0f} mean={m:7.1f} rms={rms:6.1f} A={A:8.2f} B={B:8.2f}")
    print("xc range", r[:,4].min(), r[:,4].max(), " yc range", r[:,5].min(), r[:,5].max(), " mean power median", np.median(r[:,9]))
