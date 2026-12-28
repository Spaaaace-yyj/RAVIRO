#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Identify ToF optical-axis rotation near calibrated downward camera.
Manifest CSV bag,start_s,end_s (seconds relative to first IMU header).
Collect held static level, +/- roll, +/- pitch and one mixed tilt (>=6).
Uses /raviro/tof_plane and /px4/imu; no measured height needed for rotation.
Translation is only the camera-origin approximation plus measured IMU-frame
offset, NOT calibrated. Any emitted YAML remains observe/unconfirmed.
"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from calibrate_tof_planes import read_bag, sample_normal_window
from export_openvins_config import read

ROOT=Path(__file__).resolve().parents[1]

def rotation_error(A,B):
    return float(np.degrees(np.arccos(np.clip((np.trace(A.T@B)-1.)/2.,-1.,1.))))

def rz(degrees):
    a=np.deg2rad(degrees);c,s=np.cos(a),np.sin(a)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])

def audit(samples,T_cam,offset_m):
    if len(samples)<6:raise ValueError("need >=6 static poses including tilt in two directions")
    ni=np.asarray([r[0] for r in samples]);nt=np.asarray([r[1] for r in samples])
    T_cam=np.asarray(T_cam,dtype=float);offset_m=np.asarray(offset_m,dtype=float)
    if (ni.shape!=nt.shape or ni.shape[1:]!=(3,) or T_cam.shape!=(4,4) or offset_m.shape!=(3,) or
        not all(np.isfinite(x).all() for x in (ni,nt,T_cam,offset_m))):
        raise ValueError("invalid normals or transform")
    if np.any(np.linalg.norm(ni,axis=1)<.9) or np.any(np.linalg.norm(nt,axis=1)<.9):
        raise ValueError("invalid normals")
    ni=ni/np.linalg.norm(ni,axis=1)[:,None];nt=nt/np.linalg.norm(nt,axis=1)[:,None]
    for n in (ni,nt):
        s=np.linalg.svd(n,compute_uv=False)
        if s[-1]<.12 or s[0]/s[-1]>30.:
            raise ValueError("degenerate normals: tilt around two independent axes")
    Rc=T_cam[:3,:3]
    if np.linalg.norm(Rc.T@Rc-np.eye(3))>1e-4 or abs(np.linalg.det(Rc)-1.)>1e-4:
        raise ValueError("camera rotation must be SO(3)")
    if np.linalg.norm(offset_m)>.3:raise ValueError("offset must be measured in metres (limit 0.3 m)")
    def errors(R):
        return np.degrees(np.arccos(np.clip(np.sum(ni*(nt@R.T),axis=1),-1.,1.)))
    def rms(e):return float(np.sqrt(np.mean(e**2)))
    choices=sorted((dict(optical_z_deg=k,rms_deg=rms(errors(Rc@rz(k)))) for k in (0,90,180,270)),key=lambda r:r['rms_deg'])
    U,_,Vt=np.linalg.svd(ni.T@nt)
    R=U@np.diag([1.,1.,np.linalg.det(U@Vt)])@Vt
    e=errors(R)
    # Leave-one-pose-out for a simple generalization check, not proof of calibration.
    held=[]
    for i in range(len(ni)):
        keep=np.arange(len(ni))!=i
        U,_,Vt=np.linalg.svd(ni[keep].T@nt[keep])
        Ri=U@np.diag([1.,1.,np.linalg.det(U@Vt)])@Vt
        held.append(float(np.degrees(np.arccos(np.clip(ni[i]@(Ri@nt[i]),-1.,1.)))))
    best=choices[0]['optical_z_deg'];delta=rotation_error(R,Rc@rz(best));margin=choices[1]['rms_deg']-choices[0]['rms_deg']
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=T_cam[:3,3]+offset_m
    return dict(candidates=choices,best_optical_z_deg=best,margin_deg=margin,
                fit_rms_deg=rms(e),held_out_max_deg=max(held),fit_from_candidate_deg=delta,
                translation_calibrated=False,T_imu_tof=T.ravel().tolist(),
                rotation_review_ok=bool(rms(e)<3. and max(held)<5. and delta<15. and margin>5.))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('manifest',type=Path)
    p.add_argument('--camera-chain',type=Path,default=ROOT/'config/p28_openvins/three/kalibr_imucam_chain.yaml')
    p.add_argument('--offset-imu-mm',type=float,nargs=3,metavar=('DX','DY','DZ'),help='ToF optical center minus cam2 optical center, expressed in IMU axes')
    p.add_argument('--distance-model',choices=('axial','radial'),default='axial',help='must match recorded observe diagnostics')
    p.add_argument('--flip-u',action='store_true',help='must match recorded observe parameters')
    p.add_argument('--flip-v',action='store_true')
    p.add_argument('--transpose',action='store_true')
    p.add_argument('--out',type=Path,help='write observe-only YAML, never enables fusion')
    a=p.parse_args()
    samples=[];cache={}
    with a.manifest.open(newline='') as f:
        for row in csv.DictReader(f):
            bag=(a.manifest.parent/row['bag']).resolve()
            if bag not in cache:cache[bag]=read_bag(bag)
            samples.append(sample_normal_window(*cache[bag],float(row['start_s']),float(row['end_s'])))
    T_cam=read(a.camera_chain)['cam2']['T_imu_cam']
    offset=np.zeros(3) if a.offset_imu_mm is None else np.array(a.offset_imu_mm)*.001
    result=audit(samples,T_cam,offset)
    result['offset_imu_m']=offset.tolist()
    result['translation_assumption']='cam2 origin (unknown relative offset)' if a.offset_imu_mm is None else 'cam2 origin + measured approximate offset'
    print(json.dumps(result,indent=2,allow_nan=False))
    if not result['rotation_review_ok']:raise SystemExit("ambiguous or inconsistent rotation; no config written")
    if a.out:
        cfg=(ROOT/'config/p28b_tof_observe.yaml').read_text()
        import yaml
        data=yaml.safe_load(cfg)
        params=data['raviro_openvins']['ros__parameters']
        params.update({'tof.distance_model':a.distance_model,'tof.flip_u':a.flip_u,
                       'tof.flip_v':a.flip_v,'tof.transpose':a.transpose,
                       'tof.T_imu_tof':[float(x) for x in result['T_imu_tof']],
                       'tof.mode':'observe','tof.extrinsic_confirmed':False})
        with a.out.open('x') as f:
            f.write('# Provisional rotation, translation NOT calibrated. Review before any fuse test.\n')
            yaml.safe_dump(data,f,sort_keys=False)
        print(f"Observe-only YAML: {a.out}")
    print("Do not enable fuse until physical translation, held-out tilt and timestamps have been checked.")
if __name__=='__main__':main()
