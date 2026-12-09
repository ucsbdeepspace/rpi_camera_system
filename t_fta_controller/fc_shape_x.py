exec(open("fc_shape.py").read().split("sites=[")[0])
import numpy as np
try:
    send("set_x 2048"); send("set_y 2048"); drain()
    prof=[]
    for x in range(1790, 1946, 5):
        r=dwell(x, 2115, secs=0.45, skip=0.3); prof.append((x, r["mean"]))
    prof=np.array(prof); print("static x profile @y=2115:", " ".join(f"{int(a)}:{b:.0f}" for a,b in prof))
    sl=np.gradient(prof[:,1], prof[:,0])
    sites=[("x_hi_wall", int(prof[sl.argmin(),0])), ("x_lo_wall", int(prof[sl.argmax(),0]))]
    d=4
    for name,px in sites:
        res=[dwell(px+k*d, 2115) for k in (-1,0,1)]
        slope=(res[2]["mean"]-res[0]["mean"])/(2*d); A,B=res[1]["A"],res[1]["B"]
        g_ang=0.0 if slope>0 else 180.0; m_ang=np.degrees(np.arctan2(B,A))
        print(f"{name} x={px}: P {res[0]['mean']:.0f}/{res[1]['mean']:.0f}/{res[2]['mean']:.0f} slope {slope:+.1f}/count "
              f"A={A:+.2f}±{res[1]['Asd']:.2f} B={B:+.2f}±{res[1]['Bsd']:.2f} |AB|={np.hypot(A,B):.2f} "
              f"a_eff={np.hypot(A,B)/abs(slope):.3f} angle(AB)-angle(grad)={(m_ang-g_ang+180)%360-180:+.0f} deg", flush=True)
finally:
    safe_off()
