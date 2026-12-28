#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
import pathlib,sys,numpy as np
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'tools'))
from calibrate_tof_planes import solve
# Known diverse floor normals in IMU (downward), fixed optical-to-IMU.
a=.3;c=np.cos(a);s=np.sin(a)
R=np.array([[c,-s,0],[s,c,0],[0,0,1]])@np.diag([1,-1,-1])
t=np.array([.035,-.022,-.06]);rows=[]
for x,y in [(0,0),(.35,0),(-.35,0),(0,.35),(0,-.35),(.27,.28),(-.25,-.3)]:
    n=np.array([x,y,-1.]);n/=np.linalg.norm(n)
    h=1.+.1*x
    rows.append((n,R.T@n,h,h-n@t))
v=solve(rows)
assert np.linalg.norm(np.array(v['T_imu_tof']).reshape(4,4)[:3,:3]-R)<1e-9
assert np.linalg.norm(np.array(v['translation_m'])-t)<1e-9
assert v['passes_review_thresholds']
try:solve([rows[0]]*7)
except ValueError:pass
else:raise RuntimeError('degenerate calibration accepted')
print('P28-B plane calibration: known R,t recovered; degenerate level-only rejected')
