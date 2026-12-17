cd ~/fta_camera_timing; W="--window 1500,1300,3300,3700 --step 40"; F="1,2,3,5,7,10,15,20"
echo "=== map"; timeout 900 python3 rx_pmw/map_rx_to_t.py $W --offset 5 2>&1 | grep -E "RX cmd|M \(|^ \[|semi|saved|drift"
first=1
for c in "600 840 4" "500 540 4" "700 1000 4"; do set -- $c; fd=$1; a=$2; n=$3
 echo "=== fd $fd a $a N $n"
 timeout 300 python3 t_fta_controller/dither_phase.py $W --a 60 --offsets 50 --lock-kp 0.15 --meas-fd $fd --meas-a $a --meas-n $n --label r10_fd${fd} 2>&1 | grep -E "spot P0|col x|ABORT|lost" | sort -u
 for g in 0.33 0.44; do
  read phi kx ky < <(python3 - <<PY
import numpy as np,glob
Mt=np.load(sorted(glob.glob('results/dither_phase_*_r10_fd${fd}.npz'))[-1])['Mt']; b=[]
for phi in range(0,360,5):
  c,s=np.cos(np.radians(phi)),np.sin(np.radians(phi)); L=np.array([[c,-s],[s,c]])@(-Mt)
  if L[0,0]>0 and L[1,1]>0: b.append(((abs(L[0,1])+abs(L[1,0]))/(L[0,0]+L[1,1]),phi,L[0,0],L[1,1]))
r,phi,dx,dy=min(b); print(phi, round(min($g/dx,3),3), round(min($g/dy,3),3))
PY
)
  P="--fd $fd --a $a --n $n --phi $phi --kp $kx --kp-x $kx --kp-y $ky --max-delta 150"
  if [ $first = 1 ]; then first=0; echo "--- STATIC (lock fd $fd g $g, then park)"
   timeout 900 python3 rx_pmw/track_circle.py $W --radius 10 --freqs $F $P --static --label r10_static 2>&1 | grep -E "spot|baseline|^ +[0-9]+ \||ABORT"; fi
  echo "--- track r10 fd $fd gain $g: phi $phi kp_x $kx kp_y $ky"
  timeout 900 python3 rx_pmw/track_circle.py $W --radius 10 --freqs $F $P --label r10_fd${fd}_g${g} 2>&1 | grep -E "spot|baseline|^ +[0-9]+ \||ABORT"
 done
done; echo SWEEP_DONE
