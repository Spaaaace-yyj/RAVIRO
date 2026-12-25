#!/usr/bin/env python3
"""Read-only analysis of incomplete RAVIRO ROS2 output bags, no raw images required.

The status has no header; its time is the bag receipt timestamp minus the
median IMU receipt/header offset, so the LOST instant is only approximate.
Odometry covariance uses the published base-link pose, not a hidden filter
covariance. With identity T_base_imu its position trace matches the health gate.
P25-R publishes the actual filter trace and explicit reason even after LOST.
"""
import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np

from compare_output_bags import load


def analyze(data):
    imu, odom, status = data['imu'], data['odom'], data['status']
    t0 = imu['stamp'][0]
    offset = int(np.median(imu['bag'] - imu['stamp']))
    ts = (np.array([s['bag'] for s in status], dtype=np.int64) - offset - t0)/1e9
    health = [s['health'] for s in status]
    lost = np.flatnonzero(np.array(health) == 'LOST')
    first = int(lost[0]) if len(lost) else None
    last = int(lost[-1]) if len(lost) else None
    ot = (odom['stamp'] - t0)/1e9
    cov = odom['data'][:, 7:10].sum(axis=1) if len(ot) else np.array([])
    report = {
        'imu_count': len(imu['stamp']),
        'imu_duration_s': float((imu['stamp'][-1] - t0)/1e9),
        'status_health_counts': dict(Counter(health)),
        'first_lost_receipt_aligned_s': float(ts[first]) if first is not None else None,
        'last_lost_receipt_aligned_s': float(ts[last]) if last is not None else None,
        'last_health': health[-1] if health else None,
        'last_odom_header_s': float(ot[-1]) if len(ot) else None,
        'last_published_position_cov_trace_m2': float(cov[-1]) if len(cov) else None,
        'max_published_position_cov_trace_m2': float(np.max(cov)) if len(cov) else None,
        'position_cov_trace_samples': [],
        'lost_status_reasons': dict(Counter(status[i].get('health_reason', 'not_recorded') for i in lost)),
    }
    for sec in (10, 20, 30, 40, 50, 60, 75, 90, 120):
        if len(ot) and ot[0] <= sec <= ot[-1]:
            j = int(np.argmin(np.abs(ot-sec)))
            report['position_cov_trace_samples'].append({
                'header_s': float(ot[j]), 'trace_m2': float(cov[j])})
    if len(lost):
        lost_rows = [status[i] for i in lost]
        report['lost_status_imu_valid_fraction'] = float(np.mean([s.get('imu_mask') == 63 for s in lost_rows]))
        for k in ('age_visual', 'map_count', 'visual_tracks', 'pos_variance_sum', 'gauge_vel_mismatch'):
            vs = np.array([s.get(k, np.nan) for s in lost_rows], dtype=float)
            vs = vs[np.isfinite(vs)]
            if len(vs):
                report['lost_'+k+'_median'] = float(np.median(vs))
                report['lost_'+k+'_max'] = float(np.max(vs))
    if status:
        for k in ('stereo_pairs','stereo_skipped','async_pairs','late_imu','clips','ledger_written','ledger_dropped','reset_id'):
            if k in status[-1]:
                report[k] = float(status[-1][k])
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--json', type=Path)
    args = parser.parse_args()
    result = analyze(load(args.bag))
    rendered = json.dumps(result, indent=2, allow_nan=False)
    print(rendered)
    if args.json:
        args.json.write_text(rendered+'\n', encoding='utf-8')
