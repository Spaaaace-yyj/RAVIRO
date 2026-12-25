#!/usr/bin/env python3
"""Analyze the optional RAVIRO P24-D binary event ledger.

The ledger is produced only when diagnostics.ledger_path is set. Each event
stores exact quaternion/state snapshots before and after an applied update;
world rotation increments are derived with SO(3) composition, never Euler yaw
sums. An optional output bag supplies the independent /raviro/odometry and
/px4/imu streams for window comparisons (read-only; no sensor images are used).
"""
import argparse, json, math, sqlite3, struct
from collections import Counter, defaultdict
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot

FMT_V1 = '<QQq' + 'd' * 6 + 'I' * 5 + 'B' * 4 + 'd' * 44 + 'd' * 21
FMT_V2 = FMT_V1 + 'IIfffBBBB'
FMT_V3 = FMT_V1 + "d"  # P25: post-projection gauge residual
FMT = FMT_V3
HEADER_FMT = '<QII'
KINDS = {0: 'unknown', 1: 'initialize', 2: 'propagate', 3: 'imu_input',
         4: 'landmark_promote', 5: 'landmark_observe', 6: 'msckf_final',
         7: 'zero_rate', 8: 'anchor', 9: 'reset', 10: 'range', 11: 'impact'}
ACCEPTED = 1
FINAL = 2
DEFAULT_WINDOWS = ((3., 12.), (60., 69.), (114., 120.), (132., 136.))


def align(off, n):
    return 4 + (off - 4 + n - 1) // n * n


def cdr_string(b, off):
    off = align(off, 4)
    length = struct.unpack_from('<I', b, off)[0]
    if length == 0 or off + 4 + length > len(b) or b[off + 3 + length] != 0:
        raise ValueError('invalid CDR string')
    return b[off + 4:off + 3 + length].decode(), off + 4 + length


def load_events(path):
    raw = Path(path).read_bytes()
    if len(raw) < 16:
        raise ValueError('ledger too short')
    magic, version, record_size = struct.unpack_from(HEADER_FMT, raw, 0)
    if magic != 0x50495641524f5032 or version not in (1, 2, 3):
        raise ValueError('bad ledger header')
    fmt = {1: FMT_V1, 2: FMT_V2, 3: FMT_V3}[version]
    if record_size != struct.calcsize(fmt):
        raise ValueError(f'record size {record_size} != {struct.calcsize(fmt)}')
    events = []
    for off in range(16, len(raw) - record_size + 1, record_size):
        v = struct.unpack_from(fmt, raw, off)
        e = {
            'seq': v[0], 'frame_seq': v[1], 'stamp_ns': v[2], 't': v[3],
            'dt': v[4], 'nis': v[5], 'innovation': v[6],
            'gauge_residual': v[7], 'p_trace': v[8],
            'reset_id': v[9], 'h_rows': v[10], 'poses': v[11],
            'map_count': v[12], 'flags': v[13], 'kind': v[14],
            'input_mask': v[15],
            'q_before': np.array(v[18:22]), 'q_after': np.array(v[22:26]),
            'p_before': np.array(v[26:29]), 'p_after': np.array(v[29:32]),
            'v_before': np.array(v[32:35]), 'v_after': np.array(v[35:38]),
            'a_before': np.array(v[38:41]), 'a_after': np.array(v[41:44]),
            'w_before': np.array(v[44:47]), 'w_after': np.array(v[47:50]),
            'bg_before': np.array(v[50:53]), 'bg_after': np.array(v[53:56]),
            'ba_before': np.array(v[56:59]), 'ba_after': np.array(v[59:62]),
            'P_diag': np.array(v[62:83]),
            'version': version,
            'gauge_post': v[83] if version == 3 else float('nan'),
        }
        if version == 2:
            e.update({
                'landmark_index': v[83], 'track_id': v[84],
                'depth': v[85], 'depth_sigma': v[86], 'track_age': v[87],
                'camera': v[88],
            })
        else:
            e.update({
                'landmark_index': 0, 'track_id': 0, 'depth': float('nan'),
                'depth_sigma': float('nan'), 'track_age': 0.0, 'camera': 255,
            })
        e['kind_name'] = KINDS.get(e['kind'], f'unknown_{e["kind"]}')
        events.append(e)
    return events


def load_bag(path):
    """Return first raw IMU stamp and odometry (stamp, position, quaternion xyzw)."""
    origin = None
    odom = []
    for db3 in sorted(Path(path).glob('*.db3')):
        with sqlite3.connect(f'file:{db3.resolve()}?mode=ro', uri=True) as db:
            names = {i: n for i, n in db.execute('SELECT id,name FROM topics')}
            wanted = {i: n for i, n in names.items()
                      if n in ('/px4/imu', '/raviro/odometry')}
            if not wanted:
                continue
            placeholders = ','.join('?' for _ in wanted)
            for i, _ts, b in db.execute(
                    f'SELECT topic_id,timestamp,data FROM messages '
                    f'WHERE topic_id IN ({placeholders}) ORDER BY timestamp,id',
                    tuple(wanted)):
                name = wanted[i]
                if b[:2] != b'\x00\x01':
                    raise ValueError('unsupported CDR serialization')
                sec, ns = struct.unpack_from('<iI', b, 4)
                stamp = sec * 10**9 + ns
                if name == '/px4/imu':
                    origin = stamp if origin is None else min(origin, stamp)
                else:
                    _, off = cdr_string(b, 12)
                    _, off = cdr_string(b, off)
                    d = np.frombuffer(b, dtype='<f8', offset=align(off, 8), count=7)
                    odom.append((stamp, d[:3].copy(), d[3:7].copy()))
    return origin, odom


def yaw_of(quat_xyzw):
    r = Rot.from_quat(quat_xyzw)
    m = r.as_matrix()
    return math.degrees(math.atan2(m[1, 0], m[0, 0]))


def wrap_deg(x):
    return (x + 180.) % 360. - 180.


def finite_stats(values):
    a = np.asarray([x for x in values if np.isfinite(x)], dtype=float)
    if not len(a):
        return {}
    return {'n': int(len(a)), 'min': float(a.min()), 'p50': float(np.median(a)),
            'p95': float(np.quantile(a, .95)), 'max': float(a.max()),
            'mean': float(a.mean())}


def event_geometry(e):
    rb = Rot.from_quat([e['q_before'][1], e['q_before'][2], e['q_before'][3], e['q_before'][0]])
    ra = Rot.from_quat([e['q_after'][1], e['q_after'][2], e['q_after'][3], e['q_after'][0]])
    world = ra * rb.inv()
    body = rb.inv() * ra
    world_rotvec = world.as_rotvec()
    body_rotvec = body.as_rotvec()
    rmat = world.as_matrix()
    e.update({
        'ra': ra, 'rb': rb, 'world_rotvec': world_rotvec,
        'body_rotvec': body_rotvec,
        'world_yaw_deg': math.degrees(math.atan2(rmat[1, 0], rmat[0, 0])),
    })
    return e


def summarize(events, bag=None, windows=DEFAULT_WINDOWS):
    if not events:
        raise ValueError('ledger contains no events')
    for e in events:
        event_geometry(e)

    # Detect sequence gaps caused by the bounded queue. Dropped records are
    # not present in the file; a non-contiguous seq exposes them.
    seq_gaps = [b['seq'] - a['seq'] - 1 for a, b in zip(events, events[1:])
                if b['reset_id'] == a['reset_id'] and b['seq'] > a['seq'] + 1]
    drops = int(sum(seq_gaps))
    # Event chain continuity: each before snapshot should equal the previous
    # after snapshot up to the record that follows; a break means an unlogged
    # update or reset, not a numerical yaw sum.
    breaks = 0
    continuity_deg = []
    for a, b in zip(events, events[1:]):
        if b['reset_id'] != a['reset_id']:
            continue
        r = b['rb'] * a['ra'].inv()
        ang = math.degrees(r.magnitude())
        continuity_deg.append(ang)
        if ang > 1e-3:
            breaks += 1

    origin = events[0]['stamp_ns']
    odom_rows = []
    if bag:
        bag_origin, odom = load_bag(bag)
        if bag_origin is not None:
            origin = bag_origin
        if odom:
            odom_rows = [(int(stamp), pos, quat) for stamp, pos, quat in odom]

    def rel_t(stamp_ns):
        return (int(stamp_ns) - int(origin)) * 1e-9

    kinds = defaultdict(list)
    for e in events:
        kinds[e['kind_name']].append(e)

    # P26-P uses bits 8..10 of the existing v3 flags for actual pixel
    # sources. Unknown historical events stay explicitly unclassified.
    # A mixed-camera joint Kalman update cannot be decomposed by camera.
    visual_groups = defaultdict(list)
    for e in events:
        if e['kind'] not in (4, 5, 6) or not e['flags'] & ACCEPTED:
            continue
        mask = (e['flags'] >> 8) & 7
        source = ('unknown' if mask == 0 else
                  'mixed' if mask & 4 and mask & 3 else
                  'down' if mask & 4 else 'front')
        visual_groups[e['kind_name'] + '/' + source].append(e)
    visual_sources = {}
    for label, es in sorted(visual_groups.items()):
        # Report rotational correction projection, not additive Euler yaw
        # or independent counterfactual trajectory attribution.
        visual_sources[label] = {
            'count': len(es),
            'world_rotvec_sum_deg': np.degrees(np.array(
                [e['world_rotvec'] for e in es]).sum(axis=0)).tolist(),
            'world_rotvec_abs_sum_deg': np.degrees(np.abs(np.array(
                [e['world_rotvec'] for e in es])).sum(axis=0)).tolist(),
            'h_rows': finite_stats([e['h_rows'] for e in es]),
        }
    out_kinds = {}
    for kind, es in sorted(kinds.items()):
        world = np.array([e['world_rotvec'] for e in es])
        body = np.array([e['body_rotvec'] for e in es])
        acc = [e for e in es if e['flags'] & ACCEPTED]
        out_kinds[kind] = {
            'count': len(es), 'accepted': len(acc), 'seq_first': es[0]['seq'],
            'seq_last': es[-1]['seq'], 't_first_s': rel_t(es[0]['stamp_ns']),
            't_last_s': rel_t(es[-1]['stamp_ns']),
            'reset_ids': sorted(set(e['reset_id'] for e in es)),
            'h_rows': finite_stats([e['h_rows'] for e in es]),
            'innovation': finite_stats([e['innovation'] for e in es]),
            'nis': finite_stats([e['nis'] for e in es]),
            'gauge_residual': finite_stats([e['gauge_residual'] for e in es]),
            'gauge_post': finite_stats([e['gauge_post'] for e in es]),
            'p_trace': {},
            'world_rotvec_sum_deg': np.degrees(world.sum(axis=0)).tolist(),
            'body_rotvec_sum_deg': np.degrees(body.sum(axis=0)).tolist(),
            'world_rotvec_abs_sum_deg': np.degrees(np.abs(world).sum(axis=0)).tolist(),
            'world_yaw_sum_deg': float(np.sum([e['world_yaw_deg'] for e in es])),
            'max_p_trace': float(np.max([e['p_trace'] for e in es])),
            'input_masks': dict(Counter(int(e['input_mask']) for e in es)),
            'map_count_first_last': [es[0]['map_count'], es[-1]['map_count']],
            'frame_seq_first_last': [es[0]['frame_seq'], es[-1]['frame_seq']],
        }
    # Per-window contribution; use every event's exact world rotvec, but label
    # the z component as a yaw projection rather than an Euler integration.
    out_windows = []
    for lo, hi in windows:
        es = [e for e in events if lo <= rel_t(e['stamp_ns']) <= hi]
        by_kind = {}
        for kind, kes in kinds.items():
            sel = [e for e in es if e['kind_name'] == kind]
            if sel:
                by_kind[kind] = {
                    'count': len(sel),
                    'world_rotvec_sum_deg': np.degrees(np.array(
                        [e['world_rotvec'] for e in sel]).sum(axis=0)).tolist(),
                    'world_yaw_sum_deg': float(sum(e['world_yaw_deg'] for e in sel)),
                }
        net = None
        if es:
            # Exact endpoint composition, independent of per-event sums.
            first, last = es[0], es[-1]
            r = last['ra'] * first['rb'].inv()
            net = {
                'first_s': rel_t(first['stamp_ns']),
                'last_s': rel_t(last['stamp_ns']),
                'world_rotvec_deg': np.degrees(r.as_rotvec()).tolist(),
                'world_yaw_deg': float(np.degrees(math.atan2(
                    r.as_matrix()[1, 0], r.as_matrix()[0, 0]))),
            }
        out_windows.append({
            'window_s': [lo, hi], 'event_count': len(es),
            'by_kind': by_kind, 'net_endpoint': net,
        })
    odom_windows = []
    if odom_rows:
        stamps = np.array([r[0] for r in odom_rows], dtype=np.int64)
        t = (stamps - origin) * 1e-9
        yaw = np.array([yaw_of(r[2]) for r in odom_rows])
        for lo, hi in windows:
            m = (t >= lo) & (t <= hi)
            odom_windows.append({
                'window_s': [lo, hi], 'n': int(m.sum()),
                'yaw_median_deg': float(np.median(yaw[m])) if m.any() else None,
                'yaw_std_deg': float(np.std(yaw[m])) if m.any() else None,
                'yaw_delta_to_reference_deg':
                    float(wrap_deg(np.median(yaw[m]) - np.median(yaw[
                        (t >= windows[0][0]) & (t <= windows[0][1])])))
                    if m.any() and np.any((t >= windows[0][0]) & (t <= windows[0][1]))
                    else None,
            })
    return {
        'ledger_events': len(events), 'seq_first': events[0]['seq'],
        'seq_last': events[-1]['seq'], 'seq_gaps': len(seq_gaps),
        'seq_dropped_estimate': drops, 'reset_ids': sorted(set(e['reset_id'] for e in events)),
        'origin_source': 'bag_/px4/imu' if bag and odom_rows else 'ledger_first_event',
        'origin_ns': int(origin), 'first_event_t_s': rel_t(events[0]['stamp_ns']),
        'last_event_t_s': rel_t(events[-1]['stamp_ns']),
        'continuity_breaks': breaks,
        'continuity_max_deg': max(continuity_deg) if continuity_deg else 0.0,
        'input_mask_counts': dict(Counter(int(e['input_mask']) for e in events)),
        'euler_warning': 'world_yaw_deg is a matrix yaw projection for display; '
                         'the ledger and world_rotvec use strict SO(3).',
        'kinds': out_kinds, 'visual_sources': visual_sources, 'windows': out_windows,
        'odometry_windows': odom_windows,
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('ledger', type=Path)
    p.add_argument('--bag', type=Path, help='output bag for /px4/imu and /raviro/odometry')
    p.add_argument('--json', type=Path)
    p.add_argument('--windows', nargs=8, type=float, metavar='S',
                   help='4 ordered non-overlapping pairs: origin, loop1, loop2, final')
    args = p.parse_args()
    windows = DEFAULT_WINDOWS
    if args.windows:
        windows = tuple(zip(args.windows[::2], args.windows[1::2]))
        if any(lo >= hi for lo, hi in windows) or any(
                windows[i][1] >= windows[i + 1][0] for i in range(3)):
            p.error('windows must be ordered non-overlapping pairs')
    events = load_events(args.ledger)
    result = summarize(events, args.bag, windows)
    text = json.dumps(result, indent=2, allow_nan=False, default=lambda x: x.tolist())
    if args.json:
        args.json.write_text(text + '\n')
    else:
        print(text)


if __name__ == '__main__':
    main()
