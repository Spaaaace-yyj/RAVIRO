#!/usr/bin/env python3
"""Audit complete P27 feature captures; no ROS dependency or raw image export.

Compare input signatures BEFORE interpreting a change in trajectory. Signatures
ignore pixels/calibration/noise header but include exact IMU/initialization and frame masks.
Track statistics count each camera-ID pair separately; no fusion-count claim.
"""
import argparse
import collections
import hashlib
import json
import math
import statistics
from pathlib import Path


def inspect(path):
    if Path(path).stat().st_size > 256 * 1024 * 1024 + 1024:
        raise ValueError("capture too large")
    imu_hash, frame_hash, init_hash = (hashlib.sha256() for _ in range(3))
    tracks = [dict() for _ in range(3)]
    counts = [[], [], []]
    masks = collections.Counter()
    imu, frames = 0, 0
    last, last_frame = -math.inf, -math.inf
    init, ended = False, False
    calibration = {}
    with open(path, encoding="ascii") as f:
        header = f.readline().split()
        if len(header) != 8 or header[:2] != ["RAVIRO_P27", "1"]:
            raise ValueError("invalid capture header")
        for line in f:
            if ended or len(line) > 65536:
                raise ValueError("unexpected data after footer or oversized line")
            fields = line.split()
            if not fields:
                raise ValueError("empty record")
            typ = fields[0]
            if typ == "E":
                if len(fields) != 2 or int(fields[1]) != frames or frames == 0:
                    raise ValueError("invalid footer count")
                ended = True
                continue
            if typ == "C":
                if len(fields) != 18 or int(fields[1]) not in (0, 1, 2):
                    raise ValueError("invalid calibration")
                cam = int(fields[1])
                values = tuple(map(float, fields[2:]))
                if not all(map(math.isfinite, values)) or min(values[:2]) <= 0:
                    raise ValueError("invalid camera model")
                if cam in calibration and calibration[cam] != values:
                    raise ValueError("calibration changed")
                calibration[cam] = values
                continue
            if typ not in ("I", "U", "F"):
                raise ValueError(f"unknown/aborted record: {typ}")
            t = float(fields[1])
            if not math.isfinite(t) or t < last:
                raise ValueError("nonmonotonic events")
            last = t
            if typ == "I":
                if init or len(fields) != 29:
                    raise ValueError("invalid initialization")
                init = True
                init_hash.update((" ".join(fields)+"\n").encode())
                continue
            if not init:
                raise ValueError("no initialization")
            if typ == "U":
                if len(fields) != 8:
                    raise ValueError("invalid IMU")
                imu += 1
                imu_hash.update((" ".join(fields)+"\n").encode())
                continue
            mask, n = map(int, fields[2:4])
            if not 0 < mask < 8 or not 0 <= n <= 512 or t <= last_frame or len(fields) != 4 + 4*n:
                raise ValueError("invalid frame")
            last_frame = t
            frames += 1
            masks[mask] += 1
            frame_hash.update((" ".join(fields[1:3])+"\n").encode())
            current = [0, 0, 0]
            seen = set()
            for j in range(n):
                fid, cam = map(int, fields[4+4*j:6+4*j])
                uv = list(map(float, fields[6+4*j:8+4*j]))
                if (fid <= 0 or cam not in calibration or not mask & (1 << cam)
                        or (cam, fid) in seen or not all(map(math.isfinite, uv))):
                    raise ValueError("invalid/duplicate pixel")
                seen.add((cam, fid))
                current[cam] += 1
                lifetime = tracks[cam].setdefault(fid, [t, t, 0])
                lifetime[1] = t
                lifetime[2] += 1
            for cam in range(3):
                if mask & (1 << cam):
                    counts[cam].append(current[cam])
    if not ended or not init:
        raise ValueError("missing clean footer")
    eyes = {}
    for cam, name in enumerate(("left", "right", "down")):
        v = list(tracks[cam].values())
        eyes[name] = dict(frames=len(counts[cam]),
                          median_pixels=statistics.median(counts[cam]) if counts[cam] else 0,
                          unique_tracks=len(v),
                          singleton_fraction=sum(x[2] == 1 for x in v)/len(v) if v else None,
                          at_least_three_fraction=sum(x[2] >= 3 for x in v)/len(v) if v else None,
                          median_span_s=statistics.median(x[1]-x[0] for x in v) if v else None)
    return dict(path=str(path), frames=frames, imu_after_init=imu, masks=dict(masks),
                init_sha256=init_hash.hexdigest(), imu_sha256=imu_hash.hexdigest(),
                frame_schedule_sha256=frame_hash.hexdigest(), eyes=eyes)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("captures", nargs="+")
    ap.add_argument("--require-same-input", action="store_true",
                    help="nonzero exit if init, IMU or frame masks/times differ")
    args = ap.parse_args()
    result = [inspect(p) for p in args.captures]
    keys = ("init_sha256", "imu_sha256", "frame_schedule_sha256")
    agreement = {k: len({v[k] for v in result}) == 1 for k in keys}
    print(json.dumps(dict(agreement=agreement, captures=result), indent=2))
    if args.require_same_input and not all(agreement.values()):
        raise SystemExit("input differs: frontend-only A/B is not controlled")


if __name__ == "__main__":
    main()
