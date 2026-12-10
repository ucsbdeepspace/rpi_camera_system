cd ~/fta_camera_timing
H=/tmp/claude-1000/s/366271941347/scratchpad/holdchk.py
W="--window 1410,2090,1730,2410"
F="--fd 400 --a 80 --n 4 --phi 123 --kp 0.13 --max-delta 10"
for rep in 1 2 3; do
  echo "== n_bench400_r$rep"; timeout 260 python3 -u rx_pmw/track_circle.py $W --freqs 1,2,5,10,20 $F --label n_bench400_r$rep 2>&1 | grep -E "ABORT|spot \(|baseline|^ +[0-9]+ \|"; python3 $H n_bench400_r$rep
  echo "== n_static_r$rep"; timeout 260 python3 -u rx_pmw/track_circle.py $W --freqs 1,2,5,10,20 --static --label n_static_r$rep 2>&1 | grep -E "ABORT|spot \(|baseline|^ +[0-9]+ \|"; python3 $H n_static_r$rep
done
echo "== n_hold60_400"; timeout 200 python3 -u rx_pmw/track_circle.py $W --freqs none --hold 60 $F --label n_hold60_400 2>&1 | grep -E "ABORT|spot \(|baseline"; python3 $H n_hold60_400
echo BENCH_DONE
