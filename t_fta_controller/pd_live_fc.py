import serial, time, sys, numpy as np, cv2, signal
P="/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066FFF515152827187153930-if01"
s=serial.Serial(P,460800,timeout=0.01); time.sleep(0.3); s.reset_input_buffer()
log=open(sys.argv[1],"w"); t_end=time.time()+float(sys.argv[2])
def stop(*a):
    s.write(b"!"); time.sleep(0.3); s.write(b"amp_disable\n"); time.sleep(0.2); sys.exit(0)
signal.signal(signal.SIGTERM, stop); signal.signal(signal.SIGINT, stop)
s.write(b"amp_disable\n"); time.sleep(0.1); s.write(b"adc_stream_start 1\n")
win="photodiode A0 (FTA Controller)"; cv2.namedWindow(win, cv2.WINDOW_NORMAL); cv2.resizeWindow(win, 760, 380)
hist=[]; peak=0; buf=""; last_draw=0
while time.time()<t_end:
    buf += s.read(max(1,s.in_waiting)).decode(errors="replace")
    new=[]
    while "\n" in buf:
        l,buf=buf.split("\n",1)
        if l.startswith("a "):
            try: new.append(int(l[2:]))
            except ValueError: pass
    if new:
        hist=(hist+new)[-3000:]; peak=max(peak,max(new)); log.write(f"{time.time():.3f} {np.mean(new):.1f} {max(new)}\n"); log.flush()
    if time.time()-last_draw > 0.05 and hist:
        last_draw=time.time(); cur=np.mean(hist[-50:])
        img=np.zeros((380,760,3),np.uint8); col=(0,255,0) if cur>40 else (80,80,255)
        cv2.putText(img,f"{cur:7.0f}",(20,140),cv2.FONT_HERSHEY_SIMPLEX,4.2,col,9)
        cv2.putText(img,f"counts = {cur/4095*3.3:.3f} V    peak {peak}   (4095 = 3.3 V)",(20,200),cv2.FONT_HERSHEY_SIMPLEX,0.85,(255,255,255),2)
        h=np.array(hist[-700:]); pts=np.array([[30+i, 360-int(min(v,4095)/4095*140)] for i,v in enumerate(h)],np.int32)
        cv2.polylines(img,[pts],False,(0,200,255),2)
        cv2.putText(img,"T A0, amp off, no motion   q = quit   r = reset peak",(20,30),cv2.FONT_HERSHEY_SIMPLEX,0.65,(180,180,180),2)
        cv2.imshow(win,img); k=cv2.waitKey(1)&0xFF
        if k==ord('q'): break
        if k==ord('r'): peak=0
stop()
