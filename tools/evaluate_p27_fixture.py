#!/usr/bin/env python3
"""Truth metrics for the deterministic tests/p26.cpp Room fixture only."""
import argparse
import csv
import json
import numpy as np
from scipy.spatial.transform import Rotation


def evaluate(path):
    if not path.endswith(".csv"):
        raise ValueError("use a completed CSV")
    with open(path) as f:
        r = list(csv.DictReader(f))
    def c(k):
        return np.array([float(x[k]) for x in r])
    t = c("t")
    if t[-1] < 25.9 or not np.any(t < 3):
        raise ValueError("incomplete P26 fixture")
    p = np.column_stack([c(k) for k in ("px", "py", "pz")])
    q = np.column_stack([c(k) for k in ("qx", "qy", "qz", "qw")])
    u = np.clip((t-3.)/10., 0., 2.)
    theta = 2*np.pi*u-np.sin(2*np.pi*u)
    z = np.zeros_like(t)
    gt = np.column_stack([.9*np.sin(theta), .9*(1-np.cos(theta)), z])
    rot = Rotation.from_rotvec(np.column_stack([z, z, theta])) * Rotation.from_rotvec(
        np.column_stack([.04*np.sin(theta), .05*np.sin(2*theta), z]))
    yaw = (rot.inv()*Rotation.from_quat(q)).as_euler("xyz", degrees=True)[:, 2]
    yaw = (yaw-yaw[t<3][-1]+180)%360-180
    dist = np.linalg.norm(p-gt, axis=1)
    mask = t>=3
    return dict(rows=len(r), final_pos_error_m=float(dist[-1]), rmse_m=float(np.sqrt(np.mean(dist[mask]**2))),
                final_relative_yaw_deg=float(yaw[-1]), max_abs_relative_yaw_deg=float(np.max(np.abs(yaw[mask]))),
                weak_frames=sum(x["mode"]=="WEAK" for x in r),
                mono_track_instances=int(c("mono_tracks").sum()),
                solve_ms_p50_p95_max=np.percentile(c("solve_ms"), [50,95,100]).tolist())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="+")
    print(json.dumps({p: evaluate(p) for p in parser.parse_args().csv}, indent=2))
