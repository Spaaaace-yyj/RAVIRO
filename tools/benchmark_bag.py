#!/usr/bin/env python3
"""Read-only ROS 2 bag evaluation; use the same raw input for all trials.

State age compares with the latest IMU stamp recorded in the *same output bag*,
so replay wall time is not incorrectly subtracted from the original stamps.
"""
import argparse
import json
import math
import re
import statistics
from pathlib import Path


def percentile(values, q):
    if not values:
        return None
    s = sorted(values)
    return s[math.ceil(q * len(s)) - 1]


def summarize(samples, first, start, end):
    if not samples:
        return {}
    # samples: (header_ns, xyz, latest_imu_ns, receive_ns)
    times = [(s[0] - first) / 1e9 for s in samples]
    indices = lambda w: [i for i, t in enumerate(times) if w[0] <= t <= w[1]]
    a, b = indices(start), indices(end)
    closure = None
    if a and b:
        p = [statistics.median(samples[i][1][k] for i in a) for k in range(3)]
        q = [statistics.median(samples[i][1][k] for i in b) for k in range(3)]
        dx = [q[k] - p[k] for k in range(3)]
        closure = {"xyz_m": dx, "horizontal_m": math.hypot(*dx[:2]),
                   "vertical_abs_m": abs(dx[2]), "3d_m": math.sqrt(sum(x*x for x in dx)),
                   "window_samples": [len(a), len(b)]}
    intervals = [(b[0]-a[0])/1e6 for a,b in zip(samples,samples[1:])]
    ages = [(s[2]-s[0])/1e6 for s in samples if s[2] is not None]
    duration = (samples[-1][0] - samples[0][0])/1e9
    jumps = [math.dist(a[1],b[1]) for a,b in zip(samples,samples[1:])]
    return {"count": len(samples), "duration_s": duration,
            "hz": (len(samples)-1)/duration if duration > 0 else None,
            "nonmonotonic_intervals": sum(x <= 0 for x in intervals),
            "interval_p95_ms": percentile(intervals,.95),
            "interval_max_ms": max(intervals,default=None),
            "max_adjacent_displacement_m": max(jumps,default=None),
            "imu_relative_age_p50_ms": percentile(ages,.5),
            "imu_relative_age_p95_ms": percentile(ages,.95),
            "imu_relative_age_samples": len(ages),
            "closure": closure}


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--storage", default=None)
    parser.add_argument("--imu", default="/px4/imu")
    parser.add_argument("--topics", nargs="+", default=["/raviro/odometry",
                        "/raviro/imu_propagate", "/odometry", "/imu_propagate"])
    parser.add_argument("--start", nargs=2, type=float, required=True,
                        help="static window in seconds relative to first recorded IMU")
    parser.add_argument("--end", nargs=2, type=float, required=True)
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    if not args.start[0] <= args.start[1] < args.end[0] <= args.end[1]:
        parser.error("expected ordered, disjoint start/end windows")
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    storage = args.storage
    if storage is None:
        meta = (args.bag / "metadata.yaml").read_text()
        match = re.search(r"storage_identifier:\s*(\w+)", meta)
        storage = match.group(1) if match else "sqlite3"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id=storage),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    selected = [t for t in [args.imu, *args.topics] if t in types]
    if args.imu not in selected:
        parser.error("record raw IMU in output bag to measure relative age and common test origin")
    reader.set_filter(rosbag2_py.StorageFilter(topics=selected))
    classes = {t:get_message(types[t]) for t in selected}
    imu, first = None, None
    series = {t:[] for t in args.topics}
    while reader.has_next():
        t, data, received = reader.read_next()
        msg = deserialize_message(data, classes[t])
        ns = stamp(msg)
        if t == args.imu:
            if first is None:
                first = ns
            imu = max(ns, imu if imu is not None else ns)
        elif t in series:
            p = msg.pose.pose.position
            xyz = (p.x,p.y,p.z)
            if all(math.isfinite(x) for x in xyz):
                series[t].append((ns,xyz,imu,received))
    if first is None:
        parser.error("bag contains no IMU")
    result = {t:summarize(samples,first,args.start,args.end)
              for t,samples in series.items()}
    output = json.dumps(result, indent=2, allow_nan=False)
    print(output)
    if args.json:
        args.json.write_text(output+"\n")


if __name__ == "__main__":
    main()
