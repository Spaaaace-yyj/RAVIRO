#!/usr/bin/env python3
"""Compare complete P27-A CSV with P26-U output bag. RAVIRO_01 fixed stop windows.
Only for the real config where T_base_imu is identity (as in rm_flying_robot_p25a).
The metrics are closure repeatability, not absolute truth or ATE.
"""
import argparse
import csv
import json
import numpy as np
from scipy.spatial.transform import Rotation
from compare_output_bags import load, WINS, stat, wrap


def metrics(t, pose):
    if np.any(np.diff(t) <= 0) or not np.all(np.isfinite(pose)):
        raise ValueError("nonmonotonic or nonfinite trajectory")
    yaw = np.unwrap(Rotation.from_quat(pose[:, 3:7]).as_euler('xyz')[:, 2])*180/np.pi
    med = []
    for lo, hi in WINS:
        mask = (t >= lo) & (t <= hi)
        if mask.sum() < 5:
            raise ValueError(f"insufficient samples in stop {lo}..{hi}")
        med.append((np.median(pose[mask, :3], axis=0), np.median(yaw[mask]), int(mask.sum())))
    ret = []
    for i, (p, y, count) in enumerate(med):
        d = p-med[1][0]
        ret.append(dict(window_s=WINS[i], n=count, xyz_m=d.tolist(),
                        xy_m=float(np.linalg.norm(d[:2])), abs_z_m=float(abs(d[2])),
                        closure_3d_m=float(np.linalg.norm(d)), relative_yaw_deg=float(wrap(y-med[1][1]))))
    return ret


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("p26_bag", help="P26-U output bag, including original /px4/imu")
    ap.add_argument("p27_csv", nargs="+", help="one or more completed P27 CSVs")
    args = ap.parse_args()
    old = load(args.p26_bag)
    origin = int(old["imu"]["stamp"][0])
    odom = old["odom"]
    out = {"origin_s": origin/1e9, "P26U": metrics((odom["stamp"]-origin)/1e9, odom["data"][:, :7])}
    for path in args.p27_csv:
        if not path.endswith(".csv"):
            raise ValueError("use completed .csv, never .partial")
        with open(path, newline="") as f:
            r = list(csv.DictReader(f))
        if not r:
            raise ValueError("empty file")
        def col(k): return np.array([float(x[k]) for x in r])
        tt = col("t")-origin/1e9
        poses = np.column_stack([col(k) for k in ("px","py","pz","qx","qy","qz","qw")])
        out[path] = dict(windows=metrics(tt, poses),
                         solve_ms=stat(col("solve_ms")), tracks=stat(col("current_tracks")),
                         mono_tracks=stat(col("mono_tracks")), max_gap_ms=float(np.diff(tt).max()*1000),
                         weak=sum(x["mode"]=="WEAK" for x in r),
                         consumed=int(col("consumed").sum()), repropagated=int(col("repropagated").sum()))
    print(json.dumps(out, indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
