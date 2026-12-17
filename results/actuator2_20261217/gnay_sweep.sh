cd ~/fta_camera_timing; W="--window 1500,1300,3300,3700 --step 40"; F="1,2,3,4,5,7,10"
pick() { python3 - "$1" "$2" <<'PY'
import numpy as np,glob,sys
Mt=np.load(sorted(glob.glob('results/dither_phase_*_%s.npz' % sys.argv[1]))[-1])['Mt']; g=float(sys.argv[2]); b=[]
for phi in range(0,360,5):
  c,s=np.cos(np.radians(phi)),np.sin(np.radians(phi)); L=np.array([[c,-s],[s,c]])@(-Mt)
  if L[0,0]>0 and L[1,1]>0: b.append(((abs(L[0,1])+abs(L[1,0]))/(L[0,0]+L[1,1]),phi,L[0,0],L[1,1]))
r,phi,dx,dy=min(b); print(phi, round(min(g/dx,10),3), round(min(g/dy,10),3))
PY
}
for c in "840 1 r10_fd600 0" "600 1.7 gnay_a600_y1.7 1" "500 2.4 gnay_a500_y2.4 1"; do set -- $c; a=$1; gy=$2; lab=$3; meas=$4
 echo "=== fd 600 a $a gn_ay $gy (y dither $(python3 -c "print(round($a*$gy))"))"
 if [ $meas = 1 ]; then
  timeout 300 python3 t_fta_controller/dither_phase.py $W --a 60 --offsets 50 --lock-kp 0.15 --meas-fd 600 --meas-a $a --meas-n 4 --tcmd "gn_ay $gy" --label $lab 2>&1 | grep -E "spot P0|col x|ABORT|lost|gn" | sort -u
 fi
 read phi kx ky < <(pick $lab 0.44)
 echo "--- track r10 fd 600 a $a gn_ay $gy g 0.44: phi $phi kp_x $kx kp_y $ky"
 timeout 900 python3 rx_pmw/track_circle.py $W --radius 10 --freqs $F --fd 600 --a $a --n 4 --phi $phi --kp $kx --kp-x $kx --kp-y $ky --max-delta 150 --tcmd "gn_ay $gy" --label r10_gnay_a${a}_y${gy} 2>&1 | grep -E "baseline|^ +[0-9]+ \||ABORT|gn"
done; echo SWEEP_DONE
