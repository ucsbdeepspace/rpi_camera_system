#!/usr/bin/env python3
"""Per-segment T centre spread / step / power for the newest track_circle result with a label:
    python3 rx_pmw/hold_check.py <label>"""
import numpy as np,glob,sys
f=sorted(glob.glob('/home/pi/fta_camera_timing/results/track_circle_*_%s.npz'%sys.argv[1]))[-1]
d=np.load(f,allow_pickle=True); D=d['dd']
for lab,fr,s0,s1 in d['segs']:
    k=(D[:,0]>=s0)&(D[:,0]<=s1); r=D[k]
    print('  %-8s %4.0f Hz: xc sd %.1f yc sd %.1f  |dxc| max %.0f |dyc| max %.0f  power med %.0f min %.0f'%(lab,fr,r[:,4].std(),r[:,5].std(),abs(np.diff(r[:,4])).max(),abs(np.diff(r[:,5])).max(),np.median(r[:,9]),r[:,9].min()))
