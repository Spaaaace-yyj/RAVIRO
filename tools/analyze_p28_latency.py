#!/usr/bin/env python3
"""P28 output-only ROS2 SQLite3 bag latency audit (stdlib, little-endian CDR).

The median IMU bag/header difference is removed from output age. This is
relative arrival age, not absolute exposure-to-controller latency. Also report
raw header gaps and bag receipt gaps (catch-up bursts must not appear healthy).
No ground truth or raw visual replay is assumed.
"""
import argparse
import json
import math
import sqlite3
import statistics
import struct
from pathlib import Path

TOPICS = {
    "/px4/imu": "imu", "/raviro/odometry": "backend",
    "/raviro/imu_propagate": "fast", "/raviro/p28_diagnostics": "diag",
}

def stats(values):
    v=sorted(x for x in values if math.isfinite(x))
    if not v:
        return {}
    at=.95*(len(v)-1)
    lo=int(at)
    p95=v[lo]+(at-lo)*(v[min(lo+1,len(v)-1)]-v[lo])
    return {"n":len(v),"min":v[0],"p50":statistics.median(v),"p95":p95,
            "max":v[-1],"mean":statistics.mean(v)}

def parse_diag(b):
    n=struct.unpack_from("<I",b,4)[0]
    if n<1 or 8+n>len(b) or b[7+n]!=0:
        raise ValueError("invalid String CDR")
    s=b[8:7+n].decode()
    return dict(token.split("=",1) for token in s.split() if "=" in token),s.startswith("FAILED")

def read_bag(path):
    files=[path] if path.is_file() else sorted(path.glob("*.db3"))
    if not files:
        raise ValueError("no sqlite3 db3 in "+str(path))
    events=[]
    for file in files:
        with sqlite3.connect(file.resolve().as_uri()+"?mode=ro",uri=True) as db:
            names={i:TOPICS[n] for i,n in db.execute("SELECT id,name FROM topics") if n in TOPICS}
            for i,t,b in db.execute("SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,id"):
                if i not in names:
                    continue
                if b[:2]!=b"\x00\x01":
                    raise ValueError("expected little-endian CDR")
                name=names[i]
                if name=="diag":
                    events.append((t,name,parse_diag(b)))
                else:
                    sec,ns=struct.unpack_from("<iI",b,4)
                    events.append((t,name,sec*10**9+ns))
    events.sort(key=lambda e:e[0])
    out={k:[] for k in TOPICS.values()}
    latest=None
    for received,name,value in events:
        if name=="diag":
            out[name].append((received,*value))
            continue
        if name=="imu":
            latest=value if latest is None else max(latest,value)
        out[name].append((received,value,(latest-value)/1e6 if latest is not None else math.nan))
    return out

def summarize(out):
    imu=out["imu"]
    if not imu:
        raise ValueError("record /px4/imu together with odometry")
    offset=statistics.median(x[0]-x[1] for x in imu)
    result={"imu_bag_clock_offset_ms":offset/1e6}
    for name in ("imu","backend","fast"):
        rows=out[name]
        if not rows:
            result[name]={"n":0}
            continue
        h=[x[1] for x in rows]
        r=[x[0] for x in rows]
        hd=[(b-a)/1e6 for a,b in zip(h,h[1:])]
        rd=[(b-a)/1e6 for a,b in zip(r,r[1:])]
        age=[(a-b-offset)/1e6 for a,b,_ in rows]
        result[name]={"n":len(rows),"hz":(len(h)-1)*1e9/(h[-1]-h[0]) if h[-1]>h[0] else None,
                      "header_dt_ms":stats(hd),"receipt_dt_ms":stats(rd),
                      "relative_age_ms":stats(age),"latest_imu_age_ms":stats([x[2] for x in rows]),
                      "nonmonotonic_header":sum(x<=0 for x in hd),
                      "header_gaps_over_100ms":sum(x>100 for x in hd),
                      "receipt_gaps_over_100ms":sum(x>100 for x in rd),
                      "age_over_50_pct":100*sum(x>50 for x in age)/len(age),
                      "age_over_100_pct":100*sum(x>100 for x in age)/len(age)}
    rows=out["diag"]
    initialized=[d for _,d,_ in rows if d.get("initialized")=="1"]
    result["diag"]={"n":len(rows),"initialized_n":len(initialized),
                    "failed":sum(f for _,_,f in rows),"last":rows[-1][1] if rows else {}}
    for key in ("cam_queue","imu_queue","fast_imu_queue","fast_anchor_age_ms","fast_predict_ms","cam_ms"):
        vals=[]
        for d in initialized:
            try: vals.append(float(d.get(key,"nan")))
            except ValueError: pass
        result["diag"][key]=stats(vals)
    return result

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags",nargs="+",type=Path)
    parser.add_argument("--json",type=Path)
    args=parser.parse_args()
    data={str(p):summarize(read_bag(p)) for p in args.bags}
    rendered=json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)
    if args.json:
        args.json.write_text(rendered+"\n")
    else:
        print(rendered)
