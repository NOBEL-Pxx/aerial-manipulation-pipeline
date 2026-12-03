"""Audit a certified stop query against the motion that follows it.

At sample 450 the exact branch issues a strict CLEAR from a predictive stop
sweep that starts 0.4 s ahead.  This script reconstructs the map in force at
each frame, records the stop certificate's temporal and spatial footprint, and
checks the executed frames before that future pose.

Outputs results/permit_interval_r38/summary.json.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT))
import exact_geometry as eg

CELL = .75
RADIUS = .433
HALF = CELL / 2.0
RUN = ROOT / 'results/geometry_branch_r37/exact/visible_exact_late_strict_r37'
OUT = ROOT / 'results/permit_interval_r38'


def rows(path):
    return [json.loads(x) for x in path.read_text(encoding='utf-8').splitlines() if x.strip()]


def key_point(p):
    """A cell key as stored in map deltas (already in metres)."""
    return (float(p[0]), float(p[1]), float(p[2]))


def key_index(c):
    """A lattice index returned by candidate_centres, converted to metres."""
    return (float(c[0] * CELL), float(c[1] * CELL), float(c[2] * CELL))


def cell_box(c):
    p = np.asarray(c, float) * CELL
    return p - HALF, p + HALF


def hits_with_cells(points, free, occ):
    """Exact capsule hits, returning the offending cell keys and distances."""
    centres = eg.candidate_centres(points, RADIUS, cell=CELL)
    out = []
    for c in centres:
        k = key_index(c)
        if k in free and k not in occ:
            continue
        lo, hi = cell_box(c)
        d = float(eg.polyline_box_distance(np.asarray(points, float), lo, hi))
        if d <= RADIUS + 1e-9:
            out.append(dict(cell=list(map(float, k)), label='occupied' if k in occ else 'unknown',
                            distance_m=d))
    return out


flight = np.load(RUN / 'flight.npy').astype(float)
ev = rows(RUN / 'evidence.jsonl')
deltas = []
for d in ev:
    if d.get('kind') != 'map_delta':
        continue
    p = np.asarray(d['position'], float)
    idx = int(np.argmin(np.linalg.norm(flight - p, axis=1)))
    if np.linalg.norm(flight[idx] - p) > 1e-6:
        raise ValueError(f'map delta at sample {d["sample"]} has no exact flight index')
    deltas.append((idx, d))
deltas.sort(key=lambda t: t[0])

queries = {int(d['sample']): d for d in ev if d.get('kind') == 'guarded_query'}
pchecks = {int(d['sample']): d for d in ev if d.get('kind') == 'prospective_check'}
samples = sorted(pchecks)
q450 = queries[450]
pc450 = pchecks[450]
p0 = np.asarray(q450['position'], float)
v = np.asarray(q450['velocity'], float)
speed = float(np.linalg.norm(v))
dirv = v / speed
look = float(pc450['lookahead_s'])
brake = float(pc450['brake_m'])
starts = p0 + v * look
stops = starts + dirv * brake

# Reconstruct the map at every frame from the first decision to the stop.
free, occ = set(), set()
di = 0
maps = {}
frame_rows = []
start_frame = 305
stop_frame = len(flight) - 901
for f in range(start_frame, stop_frame + 1):
    while di < len(deltas) and deltas[di][0] <= f:
        d = deltas[di][1]
        free -= {key_point(c) for c in d['removed_free']}
        free |= {key_point(c) for c in d['added_free']}
        occ -= {key_point(c) for c in d['removed_occupied']}
        occ |= {key_point(c) for c in d['added_occupied']}
        di += 1
    maps[f] = (set(free), set(occ))

# Align each decision sample s to the frame carrying the same pose (s-1).
anchor = int(np.argmin(np.linalg.norm(flight - p0, axis=1)))
if abs(anchor - 449) > 1:
    raise ValueError(f'sample 450 anchors to frame {anchor}, expected 449')

free, occ = maps[450]
certificate_cells = [key_index(c) for c in
                     eg.candidate_centres(np.asarray([starts, stops]),
                                          RADIUS, cell=CELL)]

# Exact certificate sweep on the map in force at sample 450.
cert_hits = hits_with_cells(np.asarray([starts, stops]), free, occ)
cert_checked = int(eg.capsule_hits(np.asarray([starts, stops]), RADIUS, free, occ, cell=CELL)['cells'])

# Executed interval from the decision state to the certificate start (0.4 s).
intervals = []
all_bad_cells = set()
for f in range(450, 474):
    mf, mo = maps[f]
    seg = np.asarray([flight[f - 1], flight[f]])
    hits = hits_with_cells(seg, mf, mo)
    for h in hits:
        all_bad_cells.add(tuple(h['cell']))
    intervals.append(dict(
        frame=f,
        time_s=(f - 450) / 60.0,
        position=[float(x) for x in flight[f]],
        unknown=sum(1 for h in hits if h['label'] == 'unknown'),
        occupied=sum(1 for h in hits if h['label'] == 'occupied'),
        cells=[h['cell'] for h in hits],
        min_distance_m=min([h['distance_m'] for h in hits], default=None),
    ))

bad = [r for r in intervals if r['unknown'] or r['occupied']]
# The actual body at frame 450 is within a lower cube even though the
# certificate starts at the future pose and sees none.
cert_start_distance_m = float(np.linalg.norm(starts - p0))
exec_first_bad = bad[0]['frame'] if bad else None
exec_last_bad = bad[-1]['frame'] if bad else None
first_after_450 = 450
pre_future_frames = 24
bad_pre_future = [r for r in bad if r['frame'] < 474]
bad_after_future = [r for r in bad if r['frame'] >= 474]

# All strict decisions and whether the 24 executed frames before the next
# predictive certificate contain a non-free cube.
decision_audit = []
for s in samples:
    if s < 450:
        continue
    pc = pchecks[s]
    q = queries[s]
    anchor_s = int(np.argmin(np.linalg.norm(flight - np.asarray(q['position'], float), axis=1)))
    nxt = min(s + 24, stop_frame)
    frames = range(anchor_s + 1, min(nxt, stop_frame) + 1)
    bad_s = 0
    bad_cells_s = set()
    for f in frames:
        mf, mo = maps[f]
        hits = hits_with_cells(np.asarray([flight[f - 1], flight[f]]), mf, mo)
        if hits:
            bad_s += 1
            bad_cells_s |= {tuple(h['cell']) for h in hits}
    decision_audit.append(dict(
        sample=s,
        verdict=pc['verdict'],
        unknown_cells=pc['unknown_cells'],
        occupied_cells=pc['occupied_cells'],
        brake_m=pc['brake_m'],
        anchor_frame=anchor_s,
        executed_frames=len(list(frames)),
        unfree_frames=bad_s,
        unfree_cells=sorted([list(c) for c in bad_cells_s]),
        certificate_starts_at_frame=anchor_s + 24,
    ))

summary = dict(
    schema='permit_interval_audit_v1',
    scope='exact late-strict branch; sample 450 decision and the 24 executed frames before its 0.4 s predictive certificate starts',
    decision=dict(
        sample=450,
        frame=anchor,
        position=[float(x) for x in p0],
        velocity=[float(x) for x in v],
        speed_m_s=speed,
        verdict=pc450['verdict'],
        unknown_cells=pc450['unknown_cells'],
        occupied_cells=pc450['occupied_cells'],
        checked_cells=cert_checked,
        lookahead_s=look,
        brake_m=brake,
        certificate_start=[float(x) for x in starts],
        certificate_end=[float(x) for x in stops],
        certificate_cells=len(certificate_cells),
        certificate_cell_keys=[list(c) for c in certificate_cells],
        certificate_unknown_cells=sum(1 for h in cert_hits if h['label'] == 'unknown'),
        certificate_occupied_cells=sum(1 for h in cert_hits if h['label'] == 'occupied'),
    ),
    temporal_gap=dict(
        lookahead_s=look,
        frames=pre_future_frames,
        distance_m=cert_start_distance_m,
        certificate_starts_after_s=look,
    ),
    executed_pre_future=dict(
        frames=len(intervals),
        unfree_frames=len(bad_pre_future),
        first_unfree_frame=exec_first_bad,
        last_unfree_frame=exec_last_bad,
        unknown_cells=sorted([list(c) for c in all_bad_cells]),
        certificate_bad_intersection=sorted([
            list(c) for c in
            ({tuple(h['cell']) for h in cert_hits} & all_bad_cells)]),
        max_unknown=max([r['unknown'] for r in bad], default=0),
        min_distance_m=min([r['min_distance_m'] for r in bad if r['min_distance_m'] is not None], default=None),
        rows=intervals,
    ),
    decision_audit=decision_audit,
    conclusion='a strict stop-query CLEAR covers a sweep that starts at the 0.4 s future pose; the executed interval before that pose is not part of the certificate and contains unknown cubes',
)

OUT.mkdir(exist_ok=True)
(OUT / 'summary.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
print(json.dumps({k: v for k, v in summary.items() if k not in ('executed_pre_future', 'decision_audit')}, indent=1))
print('pre_future', summary['executed_pre_future']['unfree_frames'], summary['executed_pre_future']['max_unknown'])

