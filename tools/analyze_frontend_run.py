#!/usr/bin/env python3
"""Evaluate one RAVIRO replay output bag for latency, health and closure.

The report is read-only and needs no ROS installation.  It records:
  * health / health_reason counts and LOST / COASTING episodes;
  * backend and high-frequency header rates, ages and largest gaps;
  * front / down batch rates and gaps from the status counters;
  * front / down stage timing P50/P95, late and skip counters;
  * accuracy proxy: window closure relative to the 3-12 s reference window
    (there is no external ground truth in this dataset);
  * optional --baseline comparison and --cpu per-thread / per-core sample summary.

Examples:
  python3 tools/analyze_frontend_run.py /path/to/output_dir
  python3 tools/analyze_frontend_run.py /path/to/output_dir \
      --baseline /path/to/previous_output_dir --cpu /path/to/cpu_samples.txt --check
"""
import argparse
import importlib.util
import json
import math
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("compare_output_bags", _HERE / "compare_output_bags.py")
C = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(C)


def find_bag(path):
    path = Path(path)
    if list(path.glob("*.db3")):
        return path
    if list((path / "bag").glob("*.db3")):
        return path / "bag"
    raise SystemExit(f"no *.db3 under {path}")


def pct(values, q):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    return float(np.quantile(a, q)) if len(a) else None


def st(values, scale=1.0):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    if not len(a):
        return {"n": 0}
    return {"n": int(len(a)), "p50": float(np.median(a) * scale),
            "p95": float(np.quantile(a, .95) * scale),
            "max": float(a.max() * scale), "mean": float(a.mean() * scale)}


def episodes(mask, t, max_gap_s=0.2):
    idx = np.flatnonzero(mask)
    if not len(idx):
        return []
    out = []
    start = prev = idx[0]
    for i in idx[1:]:
        if t[i] - t[prev] > max_gap_s:
            out.append((start, prev))
            start = i
        prev = i
    out.append((start, prev))
    return [{"start_s": float(t[a]), "end_s": float(t[b]), "duration_s": float(t[b] - t[a])}
            for a, b in out]


def summarize_cpu(path):
    path = Path(path)
    if not path.exists():
        return None
    threads = {}
    last_task = {}
    cur_cpu = {}
    per_core = defaultdict(lambda: [0.0, 0.0])
    temps, freqs = [], []
    first_t = last_t = None
    for line in path.read_text().splitlines():
        f = line.split()
        if not f:
            continue
        if f[0] == "T" and len(f) > 1:
            t = float(f[1])
            if first_t is None:
                first_t = t
            last_t = t
        elif f[0] == "TEMP" and len(f) > 1:
            try:
                temps.append(int(f[1]) / 1000.0)
            except ValueError:
                pass
        elif f[0] == "FREQ" and len(f) > 1:
            try:
                freqs.append(int(f[1]) / 1000.0)
            except ValueError:
                pass
        elif f[0] == "CPU" and len(f) > 2 and f[1].startswith("cpu") and f[1] != "cpu":
            pc = f[1]
            vals = [int(x) for x in f[2:]]
            if pc in cur_cpu:
                pt, pv = cur_cpu[pc]
                if t > pt:
                    busy = (sum(vals[:3]) + sum(vals[5:8])) - (sum(pv[:3]) + sum(pv[5:8]))
                    total = sum(vals) - sum(pv)
                    per_core[pc][0] += busy
                    per_core[pc][1] += total
            cur_cpu[pc] = (t, vals)
        elif f[0] == "TASK" and len(f) > 2:
            try:
                tid = int(f[1])
            except ValueError:
                continue
            s = line[line.find("("):]
            stat = s[s.rfind(")") + 2:].split()
            if len(stat) < 37:
                continue
            ut, stt, psr = int(stat[11]), int(stat[12]), int(stat[36])
            if tid in last_task:
                d = threads.setdefault(tid, {"psr": Counter(), "cpu_s": 0.0, "samples": 0})
                d["cpu_s"] += (ut - last_task[tid][0] + stt - last_task[tid][1]) / 100.0
                d["psr"][psr] += 1
                d["samples"] += 1
            last_task[tid] = (ut, stt)
    wall = (last_t - first_t) if first_t is not None and last_t is not None else 0.0
    cpu_s = sum(d["cpu_s"] for d in threads.values())
    return {
        "wall_s": wall,
        "node_cpu_s": cpu_s,
        "node_cpu_cores": cpu_s / wall if wall > 0 else None,
        "per_core_busy_pct": {pc: (100.0 * b / tt if tt else None) for pc, (b, tt) in sorted(per_core.items())},
        "temp_max_c": max(temps) if temps else None,
        "freq_min_mhz": min(freqs) if freqs else None,
        "freq_p50_mhz": pct(freqs, .5),
        "freq_max_mhz": max(freqs) if freqs else None,
        "threads": [
            {"tid": tid, "cpu_s": d["cpu_s"], "samples": d["samples"],
             "psr": {str(k): v for k, v in sorted(d["psr"].items())}}
            for tid, d in sorted(threads.items(), key=lambda kv: -kv[1]["cpu_s"])
        ],
    }


def output_metrics(summary):
    out = {}
    for k in ("odom", "fast"):
        if k not in summary:
            continue
        x = summary[k]
        gap = x.get("largest_gap_s") or [0.0, 0.0]
        out[k] = {
            "hz": x.get("hz"),
            "age_latest_imu_ms_p95": (x.get("age_latest_imu_ms") or {}).get("p95"),
            "largest_gap_ms": 1000.0 * (gap[1] - gap[0]),
            "largest_gap_header_at_s": gap[1],
            "gaps_over_100ms": x.get("gaps_over_100ms"),
            "gaps_over_250ms": x.get("gaps_over_250ms"),
            "nonmonotonic": x.get("nonmonotonic"),
            "max_step_m": x.get("max_step_m"),
            "windows": x.get("windows", []),
        }
    return out


def analyze(bag):
    d = C.load(str(bag))
    st_rows = d["status"]
    first = d["imu"]["stamp"][0]
    offset = int(np.median(d["imu"]["bag"] - d["imu"]["stamp"]))
    t = (np.array([r["bag"] for r in st_rows], dtype=np.int64) - offset - first) / 1e9
    v = lambda k: np.array([r.get(k, np.nan) for r in st_rows], dtype=float)

    health = Counter(r.get("health", "") for r in st_rows)
    reasons = Counter(r.get("health_reason", "") for r in st_rows)
    health_mask = np.array([r.get("health") == "LOST" for r in st_rows])
    coast_mask = np.array([r.get("health") == "COASTING" for r in st_rows])

    front_idx = np.flatnonzero(np.r_[False, np.diff(v("stereo_pairs")) > 0])
    down_idx = np.flatnonzero(np.r_[False, np.diff(v("mono_frames")) > 0])

    def batch_stats(name, idx):
        times = t[idx]
        gaps = np.diff(times)
        return {
            "name": name, "batches": int(len(idx)),
            "hz": float(len(idx) / (times[-1] - times[0])) if len(idx) > 1 and times[-1] > times[0] else None,
            "max_gap_ms": float(gaps.max() * 1000) if len(gaps) else None,
            "gaps_over_250ms": int((gaps > .25).sum()),
            "first_s": float(times[0]) if len(times) else None,
            "last_s": float(times[-1]) if len(times) else None,
            "timing": {k: st(v(k)[idx]) for k in (
                "left_track_ms", "left_temporal_ms", "left_detect_ms", "left_stereo_ms",
                "mono_track_ms", "mono_temporal_ms", "mono_detect_ms", "pyramid_ms",
                "decode_ms", "track_ms", "factor_ms", "map_ms",
                "front_cost_ewma_ms", "down_cost_ewma_ms") if k in st_rows[-1]},
        }

    summary = C.summarize(d)
    last = st_rows[-1]
    counters = {k: last.get(k) for k in (
        "late", "late_left", "late_right", "late_imu", "clips", "ingress_drop", "reset_id",
        "stereo_pairs", "async_pairs", "stereo_skipped", "stereo_budget_skipped",
        "mono_frames", "mono_budget_skipped", "mono_lag_skipped", "visual_skipped",
        "left_frames", "left_fused_batches", "left_fused_tracks", "mono_fused_batches", "mono_fused_tracks",
        "prep_threads", "prep_submitted", "prep_completed", "prep_evicted", "prep_failed",
        "prep_hits", "prep_misses", "batched_landmarks", "landmark_batches", "landmark_batch_rows",
        "stereo_temporal_gate", "stereo_temporal_pruned",
        "map_added", "geometry_rejected", "innovation_rejected", "map_rejected",
        "cpu_affinity", "native_image_parallel", "opencv_threads", "reordered_ms") if k in last}

    out = {
        "bag": str(bag),
        "health": {"counts": dict(health), "reasons": dict(reasons),
                   "lost_episodes": episodes(health_mask, t),
                   "coasting_episodes": episodes(coast_mask, t)},
        "outputs": output_metrics(summary),
        "frontend": {
            "front": batch_stats("front", front_idx),
            "down": batch_stats("down", down_idx),
            "front_fused": batch_stats("front_fused", np.flatnonzero(np.r_[False, np.diff(v("left_fused_batches")) > 0])),
            "down_fused": batch_stats("down_fused", np.flatnonzero(np.r_[False, np.diff(v("mono_fused_batches")) > 0])),
            "prep_hit_ratio": (last["prep_hits"] / max(1., last.get("prep_hits", 0) + last.get("prep_misses", 0))
                               if last.get("prep_threads", 0) else None),
            "late": {k: last.get(k) for k in ("late", "late_left", "late_right")},
            "age_visual_ms": st(v("age_visual"), 1000.0),
            "age_left_ms": st(v("age_left"), 1000.0),
            "age_right_ms": st(v("age_right"), 1000.0),
            "age_mono_ms": st(v("age_mono"), 1000.0),
            "queue_lag_ms": st(v("queue_lag_ms")),
            "counters": counters,
            "visual_update_hz": summary.get("status", {}).get("visual_update_hz"),
            "stereo_skip_ratio": summary.get("status", {}).get("stereo_skip_ratio"),
            "per_pair_timing_p95_ms": {
                k: (summary.get("status", {}).get("per_pair_" + k) or {}).get("p95")
                for k in ("track_ms", "factor_ms", "map_ms")
            },
            "prediction": summary.get("prediction"),
        },
        "accuracy_windows": {k: summary[k].get("windows", []) for k in ("odom", "fast") if k in summary},
    }
    return out, summary, d


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bag", type=Path)
    p.add_argument("--baseline", type=Path, help="previous output directory for delta comparison")
    p.add_argument("--cpu", type=Path, help="cpu_samples.txt from run_bench.sh")
    p.add_argument("--json", type=Path, help="write machine-readable report")
    p.add_argument("--check", action="store_true", help="exit nonzero when documented gates fail")
    p.add_argument("--min-front", type=float, default=14.0)
    p.add_argument("--min-down", type=float, default=8.0)
    p.add_argument("--max-fast-gap-ms", type=float, default=250.0)
    args = p.parse_args()

    report, summary, d = analyze(find_bag(args.bag))
    report["cpu"] = summarize_cpu(args.cpu) if args.cpu else None

    if args.baseline:
        base_report, base_summary, _ = analyze(find_bag(args.baseline))
        deltas = {}
        for k in ("odom", "fast"):
            if k in report["outputs"] and k in base_report["outputs"]:
                a, b = report["outputs"][k], base_report["outputs"][k]
                deltas[k] = {
                    "hz_delta": (a["hz"] - b["hz"]) if a.get("hz") is not None and b.get("hz") is not None else None,
                    "max_gap_ms_delta": a["largest_gap_ms"] - b["largest_gap_ms"],
                    "age_p95_ms_delta": (a["age_latest_imu_ms_p95"] or 0) - (b["age_latest_imu_ms_p95"] or 0),
                    "windows_delta": [
                        {"window_s": wa["window_s"],
                         "xyz_m": [x - y for x, y in zip(wa["xyz_m"], wb["xyz_m"])],
                         "yaw_deg": wa["rpy_deg"][2] - wb["rpy_deg"][2]}
                        for wa, wb in zip(a["windows"], b["windows"])
                    ],
                }
        ba = base_report["frontend"]
        ca = report["frontend"]
        deltas["frontend"] = {
            "front_hz_delta": (ca["front"]["hz"] or 0) - (ba["front"]["hz"] or 0),
            "down_hz_delta": (ca["down"]["hz"] or 0) - (ba["down"]["hz"] or 0),
            "front_max_gap_ms_delta": (ca["front"]["max_gap_ms"] or 0) - (ba["front"]["max_gap_ms"] or 0),
            "late_delta": (ca["late"].get("late") or 0) - (ba["late"].get("late") or 0),
            "lost_count_delta": report["health"]["counts"].get("LOST", 0) - base_report["health"]["counts"].get("LOST", 0),
            "coasting_count_delta": report["health"]["counts"].get("COASTING", 0) - base_report["health"]["counts"].get("COASTING", 0),
            "degraded_count_delta": report["health"]["counts"].get("DEGRADED", 0) - base_report["health"]["counts"].get("DEGRADED", 0),
            "age_visual_p95_ms_delta": (ca["age_visual_ms"].get("p95") or 0) - (ba["age_visual_ms"].get("p95") or 0),
            "queue_lag_p95_ms_delta": (ca["queue_lag_ms"].get("p95") or 0) - (ba["queue_lag_ms"].get("p95") or 0),
        }
        # Exact common odom header stamps: a consistency check, not ground truth.
        base_d = C.load(str(find_bag(args.baseline)))
        common, ia, ib = np.intersect1d(d["odom"]["stamp"], base_d["odom"]["stamp"], return_indices=True)
        if len(common):
            from scipy.spatial.transform import Rotation as Rot
            a = d["odom"]["data"][ia]
            b = base_d["odom"]["data"][ib]
            dp = a[:, :3] - b[:, :3]
            ya = Rot.from_quat(a[:, 3:7]).as_euler("xyz", degrees=True)[:, 2]
            yb = Rot.from_quat(b[:, 3:7]).as_euler("xyz", degrees=True)[:, 2]
            dy = (ya - yb + 180) % 360 - 180
            deltas["odom_common_stamps"] = {
                "n": int(len(common)),
                "position_rmse_m": float(np.sqrt(np.mean(np.sum(dp * dp, axis=1)))),
                "position_max_m": float(np.max(np.sqrt(np.sum(dp * dp, axis=1)))),
                "yaw_mae_deg": float(np.mean(np.abs(dy))),
                "yaw_max_deg": float(np.max(np.abs(dy))),
            }
        report["vs_baseline"] = deltas

    # Documented candidate gates.  Accuracy is reported but not gated here:
    # this dataset has no independent ground truth.
    fe = report["frontend"]
    checks = {
        "lost_zero": report["health"]["counts"].get("LOST", 0) == 0,
        "reset_zero": (fe["counters"].get("reset_id") or 0) == 0,
        "clips_zero": (fe["counters"].get("clips") or 0) == 0,
        "front_hz": (fe["front"]["hz"] or 0) >= args.min_front,
        "down_hz": (fe["down"]["hz"] or 0) >= args.min_down,
        "fast_max_gap": "fast" in report["outputs"] and report["outputs"]["fast"].get("largest_gap_ms") is not None
                        and report["outputs"]["fast"]["largest_gap_ms"] <= args.max_fast_gap_ms,
    }
    report["checks"] = {"gates": checks, "min_front_hz": args.min_front,
                        "min_down_hz": args.min_down, "max_fast_gap_ms": args.max_fast_gap_ms,
                        "note": "accuracy windows are closure proxies; no external ground truth"}

    text = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)
    if args.json:
        args.json.write_text(text + "\n")
    # concise human report
    o = report["outputs"]
    print(f"bag: {report['bag']}")
    print(f"health: {report['health']['counts']} reasons={report['health']['reasons']}")
    print(f"lost_episodes={report['health']['lost_episodes']} coasting_episodes={report['health']['coasting_episodes']}")
    for k in ("odom", "fast"):
        if k in o:
            print(f"{k}: hz={o[k]['hz']:.2f} age_p95={o[k]['age_latest_imu_ms_p95']:.1f}ms "
                  f"max_gap={o[k]['largest_gap_ms']:.1f}ms gaps>250ms={o[k]['gaps_over_250ms']}")
    print(f"front: {fe['front']['batches']} batches {fe['front']['hz']:.2f}Hz max_gap={fe['front']['max_gap_ms']:.1f}ms")
    print(f"down:  {fe['down']['batches']} batches {fe['down']['hz']:.2f}Hz max_gap={fe['down']['max_gap_ms']:.1f}ms")
    print(f"late={fe['late']} front_age_visual_p95={fe['age_visual_ms'].get('p95'):.1f}ms "
          f"queue_lag_p95={fe['queue_lag_ms'].get('p95'):.1f}ms "
          f"visual_update_hz={fe['visual_update_hz']:.2f} stereo_skip={fe['stereo_skip_ratio']:.3f}")
    print(f"per-pair p95 ms: {fe['per_pair_timing_p95_ms']}")
    for name in ("front_fused", "down_fused"):
        x = fe[name]
        print(f"{name}: batches={x['batches']} hz={x['hz']} max_gap_ms={x['max_gap_ms']}")
    if fe["prep_hit_ratio"] is not None:
        print(f"prep: hit_ratio={fe['prep_hit_ratio']:.3f}, counters=" +
              str({k:v for k,v in fe["counters"].items() if k.startswith("prep_") or k.startswith("landmark_batch")}))
    if fe.get("prediction"):
        print(f"prediction: {json.dumps(fe['prediction'], ensure_ascii=False)}")
    for name in ("front", "down"):
        timing = fe[name]["timing"]
        print(f"{name} timing p50/p95: " + " ".join(
            f"{k}={v.get('p50', float('nan')):.2f}/{v.get('p95', float('nan')):.2f}"
            for k, v in timing.items() if k in ("track_ms", "decode_ms", "left_detect_ms", "left_temporal_ms",
                                                "left_stereo_ms", "mono_track_ms", "pyramid_ms", "factor_ms", "map_ms")))
    print("accuracy windows (closure relative to 3-12s):")
    for k in ("odom", "fast"):
        for w in report["accuracy_windows"].get(k, []):
            print(f"  {k} {w['window_s']}: xyz={np.round(w['xyz_m'],2).tolist()} yaw={w['rpy_deg'][2]:.2f}deg")
    if report.get("cpu"):
        c = report["cpu"]
        print(f"cpu: node={c['node_cpu_cores']} cores temp_max={c['temp_max_c']} freq={c['freq_min_mhz']}-{c['freq_max_mhz']}MHz")
        print("per-core busy%:", {k: round(v, 1) for k, v in c["per_core_busy_pct"].items()})
        for th in c["threads"][:8]:
            print(f"  tid={th['tid']} cpu={th['cpu_s']:.1f}s psr={th['psr']}")
    if report.get("vs_baseline"):
        print("vs baseline:", json.dumps(report["vs_baseline"], indent=2, ensure_ascii=False))
    print("checks:", json.dumps(checks, ensure_ascii=False))
    if args.check and not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
