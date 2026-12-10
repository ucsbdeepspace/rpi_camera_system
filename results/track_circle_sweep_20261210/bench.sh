cd ~/fta_camera_timing
H=/tmp/claude-1000/s/366271941347/scratchpad/holdchk.py
for rep in 1 2 3; do
  echo "== k_bench_r$rep"; timeout 260 python3 -u rx_pmw/track_circle.py --freqs 1,2,5,10,20 --max-delta 10 --phi 123 --kp 0.15 --label k_bench_r$rep 2>&1 | grep -E "ABORT|spot \(|baseline|^ +[0-9]+ \|"; python3 $H k_bench_r$rep
  echo "== k_static_r$rep"; timeout 260 python3 -u rx_pmw/track_circle.py --freqs 1,2,5,10,20 --static --label k_static_r$rep 2>&1 | grep -E "ABORT|spot \(|baseline|^ +[0-9]+ \|"; python3 $H k_static_r$rep
done
echo "== k_hold60"; timeout 200 python3 -u rx_pmw/track_circle.py --freqs none --hold 60 --max-delta 10 --phi 123 --kp 0.15 --label k_hold60 2>&1 | grep -E "ABORT|spot \(|baseline"; python3 $H k_hold60
echo BENCH_DONE
