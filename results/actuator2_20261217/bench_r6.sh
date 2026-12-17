cd ~/fta_camera_timing; W="--window 1500,1300,3300,3700 --step 40"; F="1,2,3,4,5,7,10,15,20"
timeout 300 python3 t_fta_controller/dither_phase.py $W --a 60 --offsets 50 --lock-kp 0.15 --meas-fd 600 --meas-a 840 --meas-n 4 --label r6_fd600 2>&1 | grep -E "spot P0|col x|ABORT|lost" | sort -u
read phi kx ky < <(python3 - <<'PY'
import numpy as np,glob
Mt=np.load(sorted(glob.glob('results/dither_phase_*_r6_fd600.npz'))[-1])['Mt']; b=[]
for phi in range(0,360,5):
  c,s=np.cos(np.radians(phi)),np.sin(np.radians(phi)); L=np.array([[c,-s],[s,c]])@(-Mt)
  if L[0,0]>0 and L[1,1]>0: b.append(((abs(L[0,1])+abs(L[1,0]))/(L[0,0]+L[1,1]),phi,L[0,0],L[1,1]))
r,phi,dx,dy=min(b); print(phi, round(min(0.44/dx,3),3), round(min(0.44/dy,3),3))
PY
)
P="--fd 600 --a 840 --n 4 --phi $phi --kp $kx --kp-x $kx --kp-y $ky --max-delta 150"; echo "settings: $P"
for r in 1 2 3; do
 echo "--- bench r6 r$r"; timeout 900 python3 rx_pmw/track_circle.py $W --radius 6 --freqs $F $P --label r6_bench_r$r 2>&1 | grep -E "baseline|^ +[0-9]+ \||ABORT|saved"
 echo "--- static r6 r$r"; timeout 900 python3 rx_pmw/track_circle.py $W --radius 6 --freqs $F $P --static --label r6_bstatic_r$r 2>&1 | grep -E "baseline|^ +[0-9]+ \||ABORT|saved"
done
echo "--- bench r10 with ramp-in"; timeout 900 python3 rx_pmw/track_circle.py $W --radius 10 --freqs $F $P --label r10_bench_ramp_r4 2>&1 | grep -E "baseline|^ +[0-9]+ \||ABORT|saved"
echo BENCH_DONE
