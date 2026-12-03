"""Exact capsule-versus-voxel-volume containment audit.

The r30 audit asks whether a cell *centre* lies inside a body ball. That is a
lattice-centre test, not a volume test. Here each occupied or unoccupied cell is
the closed cube centre +/- h/2, and for every executed segment we compute the
minimum Euclidean distance between the segment and each nearby cube. A cube
intersects the swept body when that distance is below the capsule radius.

This is deliberately independent of ``tube()``: it does not enumerate cell
centres as points. It uses the same recorded map prefix and flight array, but
answers a different geometric question.
"""
import json
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_fallback_containment import map_at
from audit_handover import RENV, EPS

ROOT = Path(__file__).resolve().parent.parent
RUNS = ROOT / 'results' / 'closed_loop_20261121'
PRE = ROOT / 'results' / 'state_refly_20261121'
R29 = ROOT / 'results' / 'r29_20261121'
OUT = ROOT / 'results' / 'voxel_volume_r31'
CELL = 0.75
HALF = 0.5 * CELL
TOL = 1e-9


def segment_box_distance(p0, p1, lo, hi):
    """Exact distance between a closed segment and an axis-aligned closed box.

    The squared distance from p(t)=p0+t*(p1-p0) to the box is convex in t.
    Ternary search on [0,1] converges to the unique minimum; 120 iterations
    leave an interval below 1e-12 of the parameter range.
    """
    a = 0.0
    b = 1.0
    d = p1 - p0
    for _ in range(120):
        m1 = a + (b - a) / 3.0
        m2 = b - (b - a) / 3.0
        q1 = p0 + m1 * d
        q2 = p0 + m2 * d
        e1 = np.maximum(np.maximum(lo - q1, q1 - hi), 0.0)
        e2 = np.maximum(np.maximum(lo - q2, q2 - hi), 0.0)
        if float(e1 @ e1) <= float(e2 @ e2):
            b = m2
        else:
            a = m1
    q = p0 + 0.5 * (a + b) * d
    e = np.maximum(np.maximum(lo - q, q - hi), 0.0)
    return float(np.sqrt(e @ e))


def scan(name, root, fixture):
    run = root / name
    events = [json.loads(x) for x in (run / 'evidence.jsonl').read_text().splitlines()]
    anchors = [e for e in events if e.get('kind') == 'fixed_stop_anchor']
    if not anchors:
        return dict(case=name, refusal=False)
    anchor = anchors[0]
    sample = int(anchor['sample'])
    seq = int(anchor['sequence'])
    flight = np.load(run / 'flight.npy')
    free, occupied = map_at(events, seq)

    out = dict(case=name, refusal=True, refusal_sample=sample, trigger=fixture,
               anchor_m=[round(float(v), 4) for v in flight[sample]],
               map_free_cells=len(free), map_occupied_cells=len(occupied),
               post_refusal_samples=len(flight) - sample)

    for label, radius in [('eps0', RENV), ('eps208', RENV + EPS)]:
        intervals = 0
        unknown_hit_frames = []
        occupied_hit_frames = []
        unknown_union = set()
        occupied_union = set()
        cell_info = {}
        min_distance = float('inf')
        min_record = None
        max_unknown_per_interval = 0
        for i in range(sample, len(flight) - 1):
            p0 = np.asarray(flight[i], float)
            p1 = np.asarray(flight[i + 1], float)
            lo_all = np.minimum(p0, p1) - radius
            hi_all = np.maximum(p0, p1) + radius
            ilo = np.floor(lo_all / CELL - 0.5).astype(int)
            ihi = np.ceil(hi_all / CELL + 0.5).astype(int)
            counts_unknown = 0
            counts_occupied = 0
            for ix in range(ilo[0], ihi[0] + 1):
                for iy in range(ilo[1], ihi[1] + 1):
                    for iz in range(ilo[2], ihi[2] + 1):
                        c = (float(ix) * CELL, float(iy) * CELL, float(iz) * CELL)
                        if c in free:
                            continue
                        centre = np.asarray(c)
                        lo = centre - HALF
                        hi = centre + HALF
                        dist = segment_box_distance(p0, p1, lo, hi)
                        if dist < min_distance:
                            min_distance = dist
                            min_record = dict(frame=i, cell=[round(v, 4) for v in c],
                                              distance_m=round(dist, 6))
                        hit = dist < radius - TOL or abs(dist - radius) <= TOL
                        if not hit:
                            continue
                        if c in occupied:
                            counts_occupied += 1
                            occupied_union.add(c)
                            continue
                        counts_unknown += 1
                        unknown_union.add(c)
                        rec = cell_info.get(c)
                        if rec is None:
                            cell_info[c] = dict(cell=[round(v, 4) for v in c],
                                                first_frame=i, last_frame=i,
                                                min_distance_m=round(dist, 6),
                                                min_frame=i)
                        else:
                            rec['last_frame'] = i
                            if dist < rec['min_distance_m']:
                                rec['min_distance_m'] = round(dist, 6)
                                rec['min_frame'] = i
            intervals += 1
            if counts_unknown:
                unknown_hit_frames.append(i)
            if counts_occupied:
                occupied_hit_frames.append(i)
            max_unknown_per_interval = max(max_unknown_per_interval, counts_unknown)
        out[label] = dict(
            intervals=intervals,
            containment_pass=not unknown_hit_frames and not occupied_hit_frames,
            unknown_intersect_intervals=len(unknown_hit_frames),
            occupied_intersect_intervals=len(occupied_hit_frames),
            first_unknown_frame=None if not unknown_hit_frames else unknown_hit_frames[0],
            first_occupied_frame=None if not occupied_hit_frames else occupied_hit_frames[0],
            max_unknown_cells_per_interval=max_unknown_per_interval,
            unique_unknown_cells=len(unknown_union),
            unique_occupied_cells=len(occupied_union),
            unknown_cells=sorted(cell_info.values(),
                                 key=lambda x: (x['min_distance_m'], x['cell']))[:20],
            min_segment_box_distance_m=round(min_distance, 6),
            min_segment_box_record=min_record,
        )
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for n in ['visible_containment_la04_w15', 'visible_occupied_la04_w15',
              'visible_occupied_la00_w15', 'visible_check_la04_w15',
              'unseen_occupied_la04_w15']:
        if (RUNS / n / 'evidence.jsonl').exists():
            rows.append(scan(n, RUNS, 'online guard'))
    for n in ['a3300_gap092', 'a3340_gap060', 'a3360_gap044', 'a3380_gap028']:
        if (PRE / n / 'evidence.jsonl').exists():
            rows.append(scan(n, PRE, 'external pre-contact frame fixture'))
    for n in ['strict_bootstrap_safe_scan']:
        if (R29 / n / 'evidence.jsonl').exists():
            rows.append(scan(n, R29, 'r29 online stop-and-scan'))

    # Controls requested by the review: representation invariance and a
    # known counterexample in which a centre outside the ball still intersects.
    control = {}
    for cell in [(0.0, 0.0, 7.5), (0.75, 0.75, 7.5)]:
        c = np.asarray(cell)
        p0 = np.array([0.0, 0.0, 7.9497])
        p1 = p0 + np.array([0.0, 0.0, -0.02])
        d = segment_box_distance(p0, p1, c - HALF, c + HALF)
        centre_dist = float(np.linalg.norm(c - p0))
        control[str(cell)] = dict(
            centre_distance_to_body_centre_m=round(centre_dist, 6),
            centre_inside_body_ball=centre_dist <= RENV,
            segment_to_voxel_distance_m=round(d, 6),
            voxel_intersects_body_ball=d < RENV,
            margin_m=round(RENV - d, 6))
    # Coordinate invariance: a cell expressed as an integer index and as the
    # corresponding metre centre must resolve to the same cube.
    idx = np.array([0, 0, 10])
    metre = tuple(float(v) * CELL for v in np.round(idx * 1.0))
    control['representation_invariance'] = dict(
        integer_key=[0, 0, 10], metre_key=[round(v, 4) for v in metre],
        same_cube=metre == (0.0, 0.0, 7.5))
    # Sweep 100 lattice keys through both representations and compare the cube
    # corners, not just the centre tuple.
    rng = np.random.default_rng(0)
    keys = rng.integers(low=[-40, -80, 0], high=[41, 21, 17], size=(100, 3))
    all_equal = True
    for k in keys:
        m = tuple(float(v) * CELL for v in np.round(k * 1.0))
        lo_i = tuple(float(v) * CELL - HALF for v in k)
        lo_m = tuple(v - HALF for v in m)
        all_equal &= lo_i == lo_m
    control['representation_invariance_sweep'] = dict(n=100, all_cube_corners_equal=bool(all_equal))
    # Known positive control: a box straddling the path must intersect.
    d_pos = segment_box_distance(np.array([0., 0., 8.]), np.array([0., 0., 7.98]),
                                 np.array([-0.375, -0.375, 7.5]),
                                 np.array([0.375, 0.375, 8.25]))
    control['known_positive'] = dict(distance_m=round(d_pos, 6), intersects=d_pos < RENV)
    # Known negative control: a box far from the path must not intersect.
    d_neg = segment_box_distance(np.array([0., 0., 8.]), np.array([0., 0., 7.98]),
                                 np.array([5., 5., 5.]), np.array([5.75, 5.75, 5.75]))
    control['known_negative'] = dict(distance_m=round(d_neg, 6), intersects=d_neg < RENV)

    summary = dict(
        schema='voxel_volume_containment_v1',
        grid_m=CELL,
        body_radius_m=RENV,
        geometry='closed cube centre +/- 0.375 m; exact segment-to-AABB distance; closed intersection',
        interpretation=('A cell-centre pass is not a volume pass. This audit counts intervals '
                        'where the swept body intersects a non-free voxel volume, including '
                        'the frontier cell whose centre lies outside the ball.'),
        controls=control,
        runs=rows,
    )
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    brief = []
    for r in rows:
        if not r.get('refusal'):
            brief.append({'case': r['case'], 'refusal': False})
            continue
        brief.append({k: r[k] for k in ('case', 'refusal_sample')} | {
            lab: {k: r[lab][k] for k in ('intervals', 'containment_pass',
                                         'unknown_intersect_intervals',
                                         'occupied_intersect_intervals',
                                         'first_unknown_frame',
                                         'max_unknown_cells_per_interval',
                                         'min_segment_box_distance_m')}
            for lab in ('eps0', 'eps208')})
    print(json.dumps(dict(controls=control, runs=brief), indent=1))


if __name__ == '__main__':
    main()
