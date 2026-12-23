#!/usr/bin/env python3
"""Read ROS2 Humble SQLite3 output bags (little-endian CDR, known types).

Requires numpy and scipy; no ROS install needed. Read-only; intended for result
bags with raw IMU, odometry, and status. Does NOT replay sensor images or derive
ground-truth errors. Default windows are specific to dataset RAVIRO_01.
"""
import argparse, json, math, sqlite3, struct, hashlib
from pathlib import Path
from collections import Counter
import numpy as np
from scipy.spatial.transform import Rotation as Rot

WINS=((3.,12.),(60.,69.),(114.,120.),(132.,136.))
TOPICS={'/px4/imu':'imu','/raviro/odometry':'odom','/raviro/imu_propagate':'fast','/raviro/status':'status','/raviro/prediction_status':'pred','/odometry':'odom','/imu_propagate':'fast'}
def align(off,n): return 4+(off-4+n-1)//n*n
def string(b,off):
    off=align(off,4); l=struct.unpack_from('<I',b,off)[0]
    assert l>0 and off+4+l<=len(b) and b[off+3+l]==0, 'invalid CDR string'
    return b[off+4:off+3+l].decode(),off+4+l
def fields(s,ts):
    f=s.split(); d={'bag':ts,'health':f[0] if '=' not in f[0] else ''}
    for item in f:
        if '=' not in item: continue
        k,v=item.split('=',1)
        try: v=float(v)
        except ValueError: pass
        d[k]=v
    return d
def load(path):
    out={k:[] for k in TOPICS.values()}
    latest=None
    for file in sorted(Path(path).glob('*.db3')):
        with sqlite3.connect(f'file:{file.resolve()}?mode=ro',uri=True) as db:
            names={i:(n,t) for i,n,t in db.execute('SELECT id,name,type FROM topics')}
            for i,ts,b in db.execute('SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,id'):
                name,typ=names[i]
                if name not in TOPICS:continue
                k=TOPICS[name]
                if b[:2]!=b'\x00\x01': raise ValueError('unsupported serialization')
                if k in ('status','pred'):
                    assert typ=='std_msgs/msg/String'
                    out[k].append(fields(string(b,4)[0],ts));continue
                sec,ns=struct.unpack_from('<iI',b,4); stamp=sec*10**9+ns
                _,off=string(b,12)
                if k=='imu':
                    assert typ=='sensor_msgs/msg/Imu'
                    d=np.frombuffer(b,dtype='<f8',offset=align(off,8),count=37);latest=max(latest if latest is not None else stamp,stamp)
                    out[k].append((stamp,ts,*d[25:28],*d[13:16]))
                else:
                    assert typ=='nav_msgs/msg/Odometry'
                    _,off=string(b,off);d=np.frombuffer(b,dtype='<f8',offset=align(off,8),count=85)
                    out[k].append((stamp,ts,*d[:7],*d[7:43:7],float((latest-stamp)/1e6) if latest is not None else float('nan')))
    if not out['imu']:raise ValueError('no raw IMU')
    for k in ('imu','odom','fast'):
        # keep integer nanosecond stamps exact; CDR measurements are float64
        r=out[k]; out[k]={'stamp':np.array([v[0] for v in r],dtype=np.int64),'bag':np.array([v[1] for v in r],dtype=np.int64),'data':np.array([v[2:] for v in r],dtype=float)}
    return out
def stat(v):
    a=np.array(v,dtype=float);a=a[np.isfinite(a)]
    return {'n':len(a),'min':float(a.min()),'p50':float(np.median(a)),'p95':float(np.quantile(a,.95)),'max':float(a.max()),'mean':float(a.mean())} if len(a) else {}
def val(rows,k,default=float('nan')):return np.array([r.get(k,default) for r in rows],dtype=float)
def wrap(a):return (a+180)%360-180
def summarize(d):
    first=d['imu']['stamp'][0];offset=int(np.median(d['imu']['bag']-d['imu']['stamp']))
    out={}
    for k in ('odom','fast'):
        x=d[k]; ns=x['stamp'];t=(ns-first)/1e9;a=x['data']
        if len(a)==0:continue
        y=Rot.from_quat(a[:,3:7]).as_euler('xyz',degrees=True)
        start=(t>=WINS[0][0])&(t<=WINS[0][1]);
        if not start.any():raise ValueError(f'{k}: empty reference window')
        p0=np.median(a[start,:3],axis=0);y0=np.median(y[start],axis=0)
        result={'first_header_s':float(t[0]),'count':len(t),'hz':(len(t)-1)/(t[-1]-t[0]),'dt_ms':stat(np.diff(ns)/1e6),'nonmonotonic':int(np.sum(np.diff(ns)<=0)),'age_offset_ms':stat((x['bag']-ns-offset)/1e6),'age_latest_imu_ms':stat(a[:,-1]),'windows':[],'max_step_m':float(np.linalg.norm(np.diff(a[:,:3],axis=0),axis=1).max())}
        for lo,hi in WINS:
            m=(t>=lo)&(t<=hi);
            if not m.any():raise ValueError(f'{k}: empty window {lo}..{hi}')
            p=np.median(a[m,:3],axis=0)-p0;ang=wrap(np.median(y[m],axis=0)-y0)
            result['windows'].append({'window_s':[lo,hi],'n':int(m.sum()),'xyz_m':p.tolist(),'xy_m':float(np.linalg.norm(p[:2])),'3d_m':float(np.linalg.norm(p)), 'rpy_deg':ang.tolist(),'position_std_m':np.std(a[m,:3],axis=0).tolist(),'yaw_std_deg':float(np.std(wrap(y[m,2]-y0[2])))})
        dt=np.diff(ns)/1e9
        j=int(np.argmax(dt));result['largest_gap_s']=[float(t[j]),float(t[j+1])]
        result['gaps_over_100ms']=int(np.sum(dt>.1))
        result['gaps_over_250ms']=int(np.sum(dt>.25))
        out[k]=result
    rows=d['status']
    if rows:
        t=(np.array([r['bag'] for r in rows],dtype=np.int64)-offset-first)/1e9
        scale=val(rows,'scale')==1;s=[r for r,m in zip(rows,scale) if m];st=t[scale];last=s[-1]
        out['status']={'health':dict(Counter(r['health'] for r in rows)),'last':last}
        a=out['status']
        a['config']={k:dict(Counter(str(r.get(k)) for r in s)) for k in ['gauge_consistency','gyro_bias_gain','rotation_tracking','gyro_bias_guard','imu_input_mask','enabled_mask']}
        for k in ['bg_x','bg_y','bg_z','ba_x','ba_y','ba_z','track_ms','factor_ms','map_ms','visual_dp','visual_dr','visual_dbg_z','age_visual','queue_lag_ms','pnp_valid','pnp_matches','pnp_inliers','pnp_reproj','pnp_outliers','bias_anchor_x','bias_anchor_y','bias_anchor_z','bias_candidate_z','bias_uncertainty_z','bias_evidence','bias_confirmed','angular_static','zero_rate_updates']:
            v=val(s,k);a[k]=stat(v)
        a['visual_update_hz']=float(np.count_nonzero(np.diff(val(s,'age_visual'))< -1e-5)/(st[-1]-st[0]))
        a['stereo_skip_ratio']=last.get('stereo_skipped',0)/max(1,last.get('async_pairs',1))
        # distinct completed stereo-pair counts, not repeated status ticks
        sp=val(s,'stereo_pairs');ids=np.r_[True,(np.diff(sp)>0)];u=[r for r,m in zip(s,ids) if m]
        a['distinct_pair_status']=len(u)
        for k in ['pnp_valid','pnp_matches','pnp_inliers','pnp_reproj','pnp_outliers','bias_confirmed','angular_static','track_ms','factor_ms','map_ms']:
            a['per_pair_'+k]=stat(val(u,k))
        u_valid=[r for r in u if r.get('pnp_valid')==1]
        for k in ['pnp_matches','pnp_inliers','pnp_reproj','pnp_outliers']:
            a['pnp_valid_only_'+k]=stat(val(u_valid,k))
        a['bias_windows']=[]
        for lo,hi in WINS:
            m=(st>=lo)&(st<=hi)
            a['bias_windows'].append({'window_s':[lo,hi],**{k:float(np.nanmedian(val(s,k)[m])) for k in ['bg_x','bg_y','bg_z','bias_anchor_x','bias_anchor_y','bias_anchor_z','angular_static','pnp_valid','zero_rate_updates'] if k in last}})
        # Approximate per-event visual orientation correction accounting.
        # Repeated status snapshots are deduplicated by changed correction
        # signature. This is not an exact event ledger; some updates may
        # have been missed, and the adjacent odom attitude is approximate.
        phi=np.array([val(s,'visual_dtheta_'+axis) for axis in 'xyz']).T
        keys=np.array([val(s,k) for k in ('visual_dp','visual_dv','visual_dr',
                                         'visual_dtheta_x','visual_dtheta_y','visual_dtheta_z')]).T
        unique=np.r_[True,np.any(keys[1:]!=keys[:-1],axis=1)] & np.all(np.isfinite(phi),axis=1)
        if unique.any() and len(d['odom']['stamp']):
            o=d['odom']; receipt=np.array([r['bag'] for r in s],dtype=np.int64)
            ids=np.clip(np.searchsorted(o['bag'],receipt),0,len(o['bag'])-1)
            prev=np.maximum(0,ids-1)
            ids=np.where(abs(o['bag'][ids]-receipt)<abs(o['bag'][prev]-receipt),ids,prev)
            world=Rot.from_quat(o['data'][ids,3:7]).apply(phi)
            a['approx_visual_corrections']={'unique_signatures':int(unique.sum()),'from_s':WINS[0][1],'to_window_ends':[]}
            for lo,hi in WINS:
                m=unique & (st>=WINS[0][1]) & (st<=hi)
                a['approx_visual_corrections']['to_window_ends'].append({
                    'until_s':hi,'n':int(m.sum()),'world_rotvec_sum_deg':np.degrees(world[m].sum(0)).tolist(),
                    'body_rotvec_sum_deg':np.degrees(phi[m].sum(0)).tolist()})
        a['static_window_pnp']=[]
        for lo,hi in WINS:
            m=(st>=lo)&(st<=hi)&unique
            a['static_window_pnp'].append({'window_s':[lo,hi],'distinct_signatures':int(m.sum()),
                'pnp_valid_fraction':float(np.nanmean(val(s,'pnp_valid')[m])) if m.any() and 'pnp_valid' in last else None})
        if 'bias_anchor_x' in last:
            a['first_anchor']={}
            for key in ('bias_anchor_x','bias_anchor_y','bias_anchor_z'):
                v=val(rows,key);ids=np.flatnonzero(np.isfinite(v)&(np.abs(v)>1e-9))
                if len(ids):a['first_anchor'][key]={'t_approx_s':float(t[ids[0]]),'value_rad_s':float(v[ids[0]])}
            err=np.array([val(s,'rotation_gyro_err_'+axis) for axis in 'xyz']).T
            good=(val(s,'pnp_valid')==1)&unique
            a['pnp_gyro_rotation_residual_norm_deg']=stat(np.degrees(np.linalg.norm(err[good],axis=1)))
        a['bias_timeline']=[{'t':i,**{k:float(np.nanmedian(val(s,k)[(st>=i)&(st<i+10)])) for k in ['bg_x','bg_y','bg_z','bias_anchor_z','pnp_valid','angular_static','bias_confirmed'] if k in last}} for i in range(0,int(st[-1])+1,10)]
        # retrospective integrate raw IMU with recorded posterior bias; diagnostics only
        raw=d['imu'];tt=(raw['stamp']-first)/1e9;g=raw['data'][:,3:6]
        mean=g[(tt>=0)&(tt<=.98944)].mean(0)
        # use time in header axis; bag offset alignment is approximate
        bg=np.array([np.interp(tt,st,val(s,'bg_'+axis)) for axis in 'xyz']).T
        out['gyro_only']={}
        out['raw_gyro_mean_rad_s']={'initial_0_0p98944s':mean.tolist(),'windows':[]}
        for lo,hi in WINS:
            m=(tt>=lo)&(tt<=hi)
            out['raw_gyro_mean_rad_s']['windows'].append({'window_s':[lo,hi],'mean':g[m].mean(0).tolist(),'std':g[m].std(0).tolist()})
        for label,b in [('first_0p98944s_fixed',mean),('reference_window_fixed',g[(tt>=WINS[0][0])&(tt<=WINS[0][1])].mean(0)),('online',bg)]:
            gg=g-b;r=Rot.identity();yaw=[0.]
            for w,dt in zip(.5*(gg[:-1]+gg[1:]),np.diff(tt)):
                r=r*Rot.from_rotvec(w*dt);yaw.append(r.as_euler('xyz',degrees=True)[2])
            yaw=np.array(yaw);ref=np.median(yaw[(tt>=WINS[0][0])&(tt<=WINS[0][1])])
            out['gyro_only'][label]=[float(np.median(wrap(yaw[(tt>=lo)&(tt<=hi)]-ref))) for lo,hi in WINS]
    if d['pred']:
        a=d['pred'];out['prediction']={'valid':dict(Counter(str(r.get('valid')) for r in a))}
        for k in ['anchor_age_ms','visual_age_ms','replayed']:out['prediction'][k]=stat(val(a,k))
    return out
def clean(x):
    if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [clean(v) for v in x]
    if isinstance(x,np.generic):return clean(x.item())
    if isinstance(x,float) and not math.isfinite(x):return None
    return x
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('bags',nargs='+',type=Path);p.add_argument('--json',type=Path)
    p.add_argument('--windows',nargs=8,type=float,metavar='S',help='4 pairs: origin, loop1, loop2, final; seconds from first raw IMU')
    args=p.parse_args()
    global WINS
    if args.windows:
        WINS=tuple(zip(args.windows[::2],args.windows[1::2]))
        if any(lo>=hi for lo,hi in WINS) or any(WINS[i][1]>=WINS[i+1][0] for i in range(3)):
            p.error('windows must be ordered, non-overlapping pairs')
    out={};base=None
    for path in args.bags:
        d=load(path);imu=d['imu'];r=summarize(d)
        if base is None:base=imu
        r['imu']={'count':len(imu['stamp']),'same_as_first_bag':bool(np.array_equal(base['stamp'],imu['stamp']) and np.array_equal(base['data'],imu['data'])),'stamp_sha256':hashlib.sha256(imu['stamp'].astype('<i8').tobytes()).hexdigest(),'values_sha256':hashlib.sha256(imu['data'].astype('<f8').tobytes()).hexdigest(),'dt_ms':stat(np.diff(imu['stamp'])/1e6)}
        if path.name in out:raise ValueError('duplicate bag basename: '+path.name)
        out[path.name]=r
    output=json.dumps(clean(out),indent=2,ensure_ascii=False,allow_nan=False)
    if args.json:args.json.write_text(output+'\n')
    else:print(output)
if __name__=='__main__':main()
