cd ~/fta_camera_timing; W="--window 1100,600,2700,2700 --step 40"
for c in "500 540 4 0 0.44" "600 840 4 0 0.44" "700 1000 4 1 0.33 0.44" "800 1200 4 1 0.33 0.44"; do set -- $c; fd=$1; a=$2; n=$3; newp=$4; shift 4; gains="$@"
 echo "=== fd $fd a $a N $n"
 if [ $newp = 1 ]; then
  timeout 300 python3 t_fta_controller/dither_phase.py $W --a 60 --offsets 50 --lock-kp 0.15 --meas-fd $fd --meas-a $a --meas-n $n --label act2c_fd${fd} 2>&1 | grep -E "spot P0|frozen|measuring|col x|ABORT|lost" | sort -u
 fi
 for g in $gains; do
  read phi kx ky < <(python3 - <<PY
import numpy as np,glob
Mt=np.load(sorted(glob.glob('results/dither_phase_*_act2c_fd${fd}.npz'))[-1])['Mt']; b=[]
for phi in range(0,360,5):
  c,s=np.cos(np.radians(phi)),np.sin(np.radians(phi)); L=np.array([[c,-s],[s,c]])@(-Mt)
  if L[0,0]>0 and L[1,1]>0: b.append(((abs(L[0,1])+abs(L[1,0]))/(L[0,0]+L[1,1]),phi,L[0,0],L[1,1]))
r,phi,dx,dy=min(b); print(phi, round(min($g/dx,3),3), round(min($g/dy,3),3))
PY
)
  echo "--- track fd $fd gain $g: phi $phi kp_x $kx kp_y $ky"
  timeout 300 python3 rx_pmw/track_circle.py $W --radius 6.5 --freqs 1,2,5,10,20 --fd $fd --a $a --n $n --phi $phi --kp $kx --kp-x $kx --kp-y $ky --max-delta 150 --label r_act2c_fd${fd}_g${g} 2>&1 | grep -E "spot|baseline|^ +[0-9]+ \||ABORT"
 done
done; echo SWEEP_DONE
