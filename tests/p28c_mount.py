#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
import pathlib,sys,numpy as np
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'tools'))
from check_tof_mount import audit,rz
from export_openvins_config import read
root=pathlib.Path(__file__).resolve().parents[1]
T=np.asarray(read(root/'config/p28_openvins/three/kalibr_imucam_chain.yaml')['cam2']['T_imu_cam'])
# Slightly rounded Kalibr R, project only synthetic data to proper SO(3).
U,_,Vt=np.linalg.svd(T[:3,:3]);T[:3,:3]=U@Vt
offset=np.array([.015,-.006,.003])
for angle in (0,90,180,270,-180):
    R=T[:3,:3]@rz(angle)
    samples=[]
    for x,y in [(0,0),(.35,0),(-.35,0),(0,.35),(0,-.35),(.27,.28),(-.25,-.3)]:
        n=np.array([x,y,-1.]);n/=np.linalg.norm(n)
        samples.append((n,R.T@n,.7))
    result=audit(samples,T,offset)
    assert result['rotation_review_ok'] and result['best_optical_z_deg']==angle%360
    est=np.array(result['T_imu_tof']).reshape(4,4)
    assert np.linalg.norm(est[:3,:3]-R)<1e-9
    assert np.linalg.norm(est[:3,3]-T[:3,3]-offset)<1e-9
    assert not result['translation_calibrated']
    try:audit([samples[0]]*7,T,offset)
    except ValueError:pass
    else:raise RuntimeError('level-only rotation ambiguity accepted')
print('P28-C ToF mount: 0/90/180/270 and -180, relative offset, leave-one-out and level ambiguity passed')
