#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Calibrate fixed ToF->IMU transform from static floor observations.
Input manifest CSV: bag,start_s,end_s,imu_height_m
Bag must be ROS2 SQLite3 with /px4/imu and /raviro/tof_plane captured in
P28-B observe mode. Time windows relative to first IMU header. Known heights
are perpendicular distances from IMU origin to the same flat floor, metres.
Use at least six poses tilted in two independent directions. This utility
does NOT claim calibration from one level pose or unknown IMU heights.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import sqlite3
import struct
import numpy as np

def cdr_string(b, off):
    off = 4 + ((off - 4 + 3) // 4) * 4
    n = struct.unpack_from('<I', b, off)[0]
    if n < 1 or off + 4 + n > len(b):
        raise ValueError("invalid CDR string")
    return b[off+4:off+3+n].decode(),off+4+n

def read_bag(path):
    path=Path(path)
    files=sorted(path.glob('*.db3')) if path.is_dir() else [path]
    if not files:
        raise ValueError(f"no SQLite bag: {path}")
    imu, planes=[],[]
    for f in files:
        with sqlite3.connect(f'file:{f.resolve()}?mode=ro',uri=True) as db:
            for name,typ,b in db.execute("""SELECT t.name,t.type,m.data FROM messages m JOIN topics t ON t.id=m.topic_id
                    WHERE t.name IN ('/px4/imu','/raviro/tof_plane') ORDER BY m.timestamp,m.id"""):
                if b[:2] != b'\x00\x01':
                    raise ValueError("expected little-endian CDR")
                if name=='/px4/imu':
                    if typ!='sensor_msgs/msg/Imu':raise ValueError("IMU type mismatch")
                    sec,ns=struct.unpack_from('<iI',b,4)
                    _,off=cdr_string(b,12)
                    off=4+((off-4+7)//8)*8
                    x=np.frombuffer(b,'<f8',count=37,offset=off)
                    imu.append([sec+ns*1e-9,*x[13:16],*x[25:28]])
                else:
                    if typ!='std_msgs/msg/String':raise ValueError("ToF plane type mismatch")
                    st,_=cdr_string(b,4)
                    fields=dict(t.split('=',1) for t in st.split() if '=' in t)
                    if fields.get('valid')=='1':
                        planes.append([float(fields['stamp_imu']),*map(float,fields['normal_t'].split(',')),
                                       float(fields['distance_m']),float(fields['rms_m']),float(fields['inliers'])])
    if not imu or not planes:raise ValueError(f"missing IMU or valid ToF plane diagnostics in {path}")
    imu=np.asarray(imu);planes=np.asarray(planes)
    t0=imu[0,0];imu[:,0]-=t0;planes[:,0]-=t0
    return imu,planes

def sample_normal_window(imu,planes,lo,hi):
    """Static normals and perpendicular distance; no measured IMU height needed."""
    if not (np.isfinite(lo) and np.isfinite(hi) and hi-lo>=1.0):
        raise ValueError("each window must last >=1 s")
    w=imu[(imu[:,0]>=lo)&(imu[:,0]<=hi)]
    p=planes[(planes[:,0]>=lo)&(planes[:,0]<=hi)]
    if len(w)<50 or len(p)<8:raise ValueError("insufficient stable IMU/ToF samples in window")
    ga=w[:,4:7].mean(axis=0)
    if not np.isfinite(w).all() or not np.isfinite(p).all() or abs(np.linalg.norm(ga)-9.81)>.35:
        raise ValueError("nonfinite or invalid gravity")
    if np.linalg.norm(w[:,1:4],axis=1).max()>.18 or np.sqrt(np.mean(np.sum((w[:,4:7]-ga)**2,axis=1)))>.3:
        raise ValueError("motion in static calibration window")
    ni=-ga/np.linalg.norm(ga) # downward; plane normal facing floor
    nt=p[:,1:4].mean(axis=0)
    if np.linalg.norm(nt)<.9:raise ValueError("invalid plane normals")
    nt/=np.linalg.norm(nt)
    angles=np.rad2deg(np.arccos(np.clip(p[:,1:4]@nt,-1,1)))
    if np.quantile(angles,.95)>3.0 or np.std(p[:,4])>.025:
        raise ValueError("unstable fitted plane")
    return ni,nt,float(np.median(p[:,4]))

def sample_window(imu,planes,lo,hi,h):
    if not (np.isfinite(h) and h>0.):
        raise ValueError("positive measured IMU height required")
    ni,nt,d=sample_normal_window(imu,planes,lo,hi)
    return ni,nt,h,d

def solve(samples):
    if len(samples)<6:raise ValueError("need at least six independently tilted measured poses")
    ni=np.array([x[0] for x in samples]);nt=np.array([x[1] for x in samples])
    h=np.array([x[2] for x in samples]);d=np.array([x[3] for x in samples])
    if not all(np.isfinite(a).all() for a in (ni,nt,h,d)):
        raise ValueError("nonfinite calibration sample")
    ni=ni/np.linalg.norm(ni,axis=1)[:,None];nt=nt/np.linalg.norm(nt,axis=1)[:,None]
    sv=np.linalg.svd(ni,compute_uv=False)
    cond=sv[0]/max(sv[-1],1e-15)
    if sv[-1]<.12 or cond>30.:
        raise ValueError(f"degenerate plane normals (condition={cond:.1f}): tilt around two axes")
    # Wahba: n_I = R_I_T n_T; distance relation n_I^T t = h_IMU - d_T.
    U,_,Vt=np.linalg.svd(ni.T@nt)
    R=U@np.diag([1.,1.,np.linalg.det(U@Vt)])@Vt
    t=np.linalg.lstsq(ni,h-d,rcond=None)[0]
    angular=np.rad2deg(np.arccos(np.clip(np.sum(ni*(nt@R.T),axis=1),-1,1)))
    residual=ni@t-(h-d)
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=t
    result={"T_imu_tof":T.ravel().tolist(),"translation_m":t.tolist(),
            "normal_condition":float(cond),"normal_rms_deg":float(np.sqrt(np.mean(angular**2))),
            "distance_rms_m":float(np.sqrt(np.mean(residual**2))),"poses":len(samples)}
    result["passes_review_thresholds"]=bool(result["normal_rms_deg"]<3.0 and result["distance_rms_m"]<.025 and np.linalg.norm(t)<1.)
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('manifest',type=Path,help="CSV bag,start_s,end_s,imu_height_m")
    args=p.parse_args()
    samples=[];cache={}
    with args.manifest.open(newline='') as f:
        for row in csv.DictReader(f):
            bag=(args.manifest.parent/row['bag']).resolve()
            if bag not in cache:cache[bag]=read_bag(bag)
            samples.append(sample_window(*cache[bag],float(row['start_s']),float(row['end_s']),float(row['imu_height_m'])))
    result=solve(samples)
    print(json.dumps(result,indent=2,allow_nan=False))
    print("Review on held-out poses; do not enable fusion merely because the numerical fit passed.")
    if not result['passes_review_thresholds']:raise SystemExit(2)
if __name__=='__main__':main()
