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
patched_d={}
for line in (base/'P28D_PATCHED_BLOBS.txt').read_text().splitlines():
    old,new,path=line.split('  ',2)
    assert path not in patched_d and patched[path][1]==old,path
    patched_d[path]=(old,new)
assert set(patched_d)=={'ov_msckf/src/core/VioManager.cpp','ov_msckf/src/core/VioManager.h'}
patched_e={}
for line in (base/'P28E_PATCHED_BLOBS.txt').read_text().splitlines():
    old,new,path=line.split('  ',2)
    assert path not in patched_e,path
    patched_e[path]=(old,new)
assert set(patched_e)=={
    'ov_core/src/track/TrackKLT.cpp','ov_core/src/track/TrackKLT.h','ov_core/src/utils/sensor_data.h',
    'ov_msckf/src/core/VioManager.h','ov_msckf/src/state/Propagator.cpp','ov_msckf/src/state/Propagator.h'}
for line in (base/'UPSTREAM_BLOBS.txt').read_text().splitlines():
    expected,path=line.split('  ',1)
    if path in patched:
        old,new=patched[path]
        assert old==expected,path
        expected=new
    if path in patched_d:
        old,new=patched_d[path]
        assert old==expected,path
        expected=new
    if path in patched_e:
        old,new=patched_e[path]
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
# ROS parameter YAML string enums must remain strings under YAML 1.1.
# PyYAML reproduces the bare off/on -> bool issue; this is an offline check,
# not a substitute for exercising rcl_yaml_param_parser on target hardware.
bias=read(ROOT/'config/p28c_a7z_bias.yaml')['raviro_openvins']['ros__parameters']
tof=read(ROOT/'config/p28b_tof_observe.yaml')['raviro_openvins']['ros__parameters']
assert type(bias['tof.mode']) is str and bias['tof.mode']=='off'
assert type(tof['tof.mode']) is str and tof['tof.mode']=='observe'
assert type(tof['tof.distance_model']) is str and tof['tof.distance_model']=='axial'
assert type(bias['bias.startup_prior']) is bool and bias['bias.startup_prior']
assert type(bias['bias.prior_search_sec']) is float and bias['bias.prior_search_sec']==8.
assert type(tof['tof.extrinsic_confirmed']) is bool and not tof['tof.extrinsic_confirmed']
print('P28 ROS parameter YAML enum types verified')
rt=read(ROOT/'config/p28d_a7z_realtime.yaml')['raviro_openvins']['ros__parameters']
assert rt['tof.mode']=='off' and type(rt['tof.mode']) is str
assert rt['realtime.independent_fast'] is True and rt['realtime.active_visualization'] is False
assert rt['realtime.camera_deadline_ms']>=rt['reorder_ms']+40
print('P28 calibration, matched profiles, P28-A and chained P28-D vendor patches verified')

e=read(ROOT/'config/p28e_a7z_robust.yaml')['raviro_openvins']['ros__parameters']
assert all(e[k]==v for k,v in rt.items())
assert e['robust.static_start'] and e['robust.impact_noise'] and e['robust.health_gate']
assert e['realtime.prepare_ahead'] and not e['bias.startup_prior']
print('P28-E opt-in profile and chained vendor blob contract verified')
