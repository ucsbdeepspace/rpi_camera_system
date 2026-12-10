cd ~/fta_camera_timing; W=1410,2090,1730,2410
ovr() { python3 -c "
import sys,time,serial; sys.path.insert(0,'t_fta_controller')
from acquire_track import TLink,T_PORT,BAUD
s=serial.Serial(T_PORT,BAUD,timeout=0.002); time.sleep(0.3); s.reset_input_buffer(); print(TLink(s).status()[8])"; }
for c in "500 150" "700 380" "800 560"; do set -- $c; fd=$1; a=$2
 echo "=== fd $fd a $a  overruns before: $(ovr)"
 python3 t_fta_controller/dither_phase.py --window $W --offsets 5 --meas-fd $fd --meas-a $a --meas-n 4 --label fd${fd}b 2>&1 | grep -E "spot P0|measuring|col x" | sort -u
 o=$(ovr); echo "overruns after phase: $o"; [ "$o" != "0" ] && { echo STOP_OVERRUN; break; }
 read phi kx ky < <(python3 - <<PY
import numpy as np,glob
Mt=np.load(sorted(glob.glob('results/dither_phase_*_fd${fd}b.npz'))[-1])['Mt']; b=[]
for phi in range(0,360,5):
  c,s=np.cos(np.radians(phi)),np.sin(np.radians(phi)); L=np.array([[c,-s],[s,c]])@(-Mt)
  if L[0,0]>0 and L[1,1]>0: b.append(((abs(L[0,1])+abs(L[1,0]))/(L[0,0]+L[1,1]),phi,L[0,0],L[1,1]))
r,phi,dx,dy=min(b); print(phi, round(min(0.107/dx,0.3),3), round(min(0.21/dy,0.3),3))
PY
)
 echo "track fd $fd phi $phi kp_x $kx kp_y $ky"
 python3 rx_pmw/track_circle.py --window $W --freqs 1,2,5,10 --max-delta 10 --fd $fd --a $a --n 4 --phi $phi --kp $kx --kp-x $kx --kp-y $ky --label m_fd${fd}b 2>&1 | grep -E "baseline|^ +[0-9]+ \||ABORT" 
 o=$(ovr); echo "overruns after track: $o"; [ "$o" != "0" ] && { echo STOP_OVERRUN; break; }
done; echo SWEEP_DONE
