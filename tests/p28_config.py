#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
import hashlib, pathlib, sys, tempfile
ROOT=pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from export_openvins_config import read
from export_p28_openvins_config import generate

base=ROOT/'third_party/open_vins'
patched={}
for line in (base/'P28A_PATCHED_BLOBS.txt').read_text().splitlines():
    old,new,path=line.split('  ',2)
    assert path not in patched,path
    patched[path]=(old,new)
assert set(patched)=={
    'ov_msckf/src/core/VioManager.cpp','ov_msckf/src/core/VioManager.h',
    'ov_msckf/src/update/UpdaterMSCKF.cpp','ov_msckf/src/update/UpdaterMSCKF.h',
    'ov_msckf/src/update/UpdaterSLAM.cpp','ov_msckf/src/update/UpdaterSLAM.h',
}
for line in (base/'UPSTREAM_BLOBS.txt').read_text().splitlines():
    expected,path=line.split('  ',1)
    if path in patched:
        old,new=patched[path]
        assert old==expected,path
        expected=new
    data=(base/path).read_bytes()
    assert hashlib.sha1(f'blob {len(data)}\0'.encode()+data).hexdigest()==expected,path
with tempfile.TemporaryDirectory() as t:
    dest=pathlib.Path(t)
    source=ROOT/'config/rm_flying_robot_p25a.yaml'
    generate(source,base/'config/euroc_mav',dest,190.33)
    for mode in ('stereo','three'):
        for filename in ('estimator_config.yaml','kalibr_imucam_chain.yaml','kalibr_imu_chain.yaml'):
            assert (dest/mode/filename).read_bytes()==(ROOT/'config/p28_openvins'/mode/filename).read_bytes(),(mode,filename)
    stereo=read(dest/'stereo/estimator_config.yaml')
    three=read(dest/'three/estimator_config.yaml')
    changes={k for k in stereo if stereo[k]!=three[k]}
    assert changes=={'max_cameras','max_clones','num_pts','init_max_features','record_timing_filepath'}
    a=read(dest/'stereo/kalibr_imucam_chain.yaml');b=read(dest/'three/kalibr_imucam_chain.yaml')
    assert set(a)=={'cam0','cam1'} and set(b)=={'cam0','cam1','cam2'}
    assert a['cam0']==b['cam0'] and a['cam1']==b['cam1']
    assert abs(b['cam2']['timeshift_cam_imu']+0.005995879439673315)<1e-12
    assert b['cam2']['cam_overlaps']==[]
    assert stereo['num_pts']//2==three['num_pts']//3
    assert stereo['init_max_features']//2==three['init_max_features']//3
print('P28 calibration, matched profiles and original upstream blobs + six explicit P28-A patches verified')
