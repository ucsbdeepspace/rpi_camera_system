cd ~/fta_camera_timing; W="--window 1500,1300,3300,3700 --step 40"; F="1,2,3,4,5,7,10,20"
P="--fd 600 --a 840 --n 4 --phi 170 --kp 0.862 --kp-x 0.862 --kp-y 3 --max-delta 150"
for r in 1 2 3; do
 echo "--- bench r$r"; timeout 900 python3 rx_pmw/track_circle.py $W --radius 10 --freqs $F $P --label r10_bench_r$r 2>&1 | grep -E "baseline|^ +[0-9]+ \||ABORT|saved"
 if [ $r != 3 ]; then echo "--- static r$r"; timeout 900 python3 rx_pmw/track_circle.py $W --radius 10 --freqs $F $P --static --label r10_bstatic_r$r 2>&1 | grep -E "baseline|^ +[0-9]+ \||ABORT|saved"; fi
done; echo BENCH_DONE
