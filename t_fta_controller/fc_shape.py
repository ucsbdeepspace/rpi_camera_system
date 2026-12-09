import serial, time, sys, numpy as np, signal, json
P="/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066FFF515152827187153930-if01"
s=serial.Serial(P,460800,timeout=0.05); time.sleep(0.3); s.reset_input_buffer()
def send(c, wait=0.03): s.write((c+"\n").encode()); time.sleep(wait)
def drain(): return s.read(50000).decode(errors="replace")
def safe_off(*a):
    s.write(b"!"); time.sleep(0.1); send("stop",0.1); send("amp_disable",0.2); s.reset_input_buffer()
    send("get_status",0.4); print("final:", [l for l in drain().splitlines() if l.startswith("status")])
    if a: sys.exit(1)
signal.signal(signal.SIGINT, safe_off); signal.signal(signal.SIGTERM, safe_off)
for c in ["set_fd_ 200.0","set_a 20","set_n 8","set_phi_deg 0.0","set_dummy_toggle 0","set_beta 0.100000",
          "set_kp_x 0","set_kp_y 0","set_ki_x 0","set_ki_y 0","set_kd_x 0","set_kd_y 0","set_ctrl_u_limit 2",
          "set_control_update_mode 1","set_ascent_thresh 1"]: send(c)
drain()
def dwell(x, y, secs=2.0, skip=0.5):
    send("stop",0.05); send(f"set_x {x}"); send(f"set_y {y}",0.05); drain()
    send("dither_start",0.0); t0=time.time(); rows=[]; buf=""
    while time.time()-t0 < secs:
        buf += s.read(8000).decode(errors="replace")
        while "\n" in buf:
            l,buf=buf.split("\n",1)
            if l.startswith("dd,") and time.time()-t0>skip:
                p=l.strip().split(",")
                try: rows.append([float(v) for v in p[1:11]])
                except ValueError: pass
    r=np.array(rows)  # seq,now,dt,xc,yc,s,A,B,mean,rms
    return dict(x=x,y=y,n=len(r),xc=r[:,3].mean(),yc=r[:,4].mean(),A=r[:,6].mean(),B=r[:,7].mean(),
                Asd=r[:,6].std(),Bsd=r[:,7].std(),mean=r[:,8].mean())
sites=[("x_hi",(1898,2115),(1,0)),("x_lo",(1845,2115),(1,0)),("y_hi",(1865,2160),(0,1)),("y_lo",(1865,2068),(0,1))]
d=4; out=[]
try:
    # start from zero output, then go to first site
    send("set_x 2048"); send("set_y 2048"); drain()
    for name,(px,py),(ux,uy) in sites:
        res=[dwell(px+k*d*ux, py+k*d*uy) for k in (-1,0,1)]
        slope=(res[2]["mean"]-res[0]["mean"])/(2*d)
        A,B=res[1]["A"],res[1]["B"]
        g_ang=np.degrees(np.arctan2(uy*slope, ux*slope)); m_ang=np.degrees(np.arctan2(B,A))
        aeff=np.hypot(A,B)/abs(slope) if slope else float('nan')
        lag=(m_ang-g_ang+180)%360-180
        print(f"{name}: centre ({res[1]['xc']:.0f},{res[1]['yc']:.0f}) P {res[0]['mean']:.0f}/{res[1]['mean']:.0f}/{res[2]['mean']:.0f} "
              f"slope {slope:+.1f}/count  A={A:+.2f}±{res[1]['Asd']:.2f} B={B:+.2f}±{res[1]['Bsd']:.2f}  "
              f"|AB|={np.hypot(A,B):.2f}  a_eff={aeff:.3f} counts  angle(AB)-angle(grad)={lag:+.0f} deg", flush=True)
        out.append(dict(site=name,res=res,slope=slope,aeff=aeff,lag=lag))
finally:
    safe_off()
    json.dump(out, open("fc_shape.json","w"), indent=1, default=float)
