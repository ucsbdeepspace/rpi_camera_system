import serial, sys, time
P='/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066AFF343433464757215042-if01'
s=serial.Serial(P,460800,timeout=0.05); time.sleep(0.1); s.reset_input_buffer()
for c in sys.argv[1:]:
    s.write((c+'\n').encode()); t=time.time(); buf=b''
    while time.time()-t<0.8:
        buf+=s.read(max(1,s.in_waiting))
    print('>',c); print(buf.decode(errors='replace').strip())
