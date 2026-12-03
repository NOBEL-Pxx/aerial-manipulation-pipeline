"""Frame-sample sphere-versus-voxel-volume audit.

The continuous-time ledger counted a frame as contained when the body *centre*
lay inside a free cell. This script asks the volume question at the same
30,636 frame samples: a frame fails when the ball of radius r_env intersects
any cell that the certificate in force does not mark free. Each cell is the
closed cube centre +/- 0.75/2 m; the distance from the body point to the cube is
computed exactly (point-to-AABB), not from centre to centre.

This is a frame-sample audit, not the segment audit: a failure can occur inside
a segment whose two endpoints pass.  It exists to count how far the published
frame-level pass is from a volume pass.
"""
import json
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay
from audit_exec_region import CASES, positions_of
from audit_monitor_lead import frames_of, in_force
from audit_handover import RENV, EPS

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results' / 'volumetric_semantics_r31'
CELL = 0.75
HALF = 0.5 * CELL


def point_box_distance(p, lo, hi):
    e = np.maximum(np.maximum(lo - p, p - hi), 0.0)
    return float(np.sqrt(e @ e))


def permit_index(tl, n):
    """Last certificate at or before each frame; -1 when that one is blocked."""
    idx = np.full(n, -1, int)
    k = 0
    last = -1
    for i in range(n):
        while k < len(tl) and tl[k][0] <= i:
            last = k
            k += 1
        if last >= 0 and tl[last][1] != 'blocked':
            idx[i] = last
    return idx


def scan(rel):
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    pos, sp, dh = frames_of(run, len(positions_of(run)))
    n = len(pos)
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    fidx = permit_index(tl, n)
    out = dict(case=Path(rel).name, frames=int(n))

    for label, radius in [('eps0', RENV), ('eps015', RENV + 0.015),
                          ('eps208', RENV + EPS), ('eps400', RENV + 0.400),
                          ('eps1200', RENV + 1.200)]:
        fail = 0
        occ_fail = 0
        first = None
        worst = (0.0, None)
        closest = (float('inf'), None)
        certs = set()
        cells = set()
        for i in range(n):
            j = fidx[i]
            if j < 0:
                continue
            free, occ = tl[j][3], tl[j][2]
            p = pos[i]
            near = 0
            near_occ = False
            frame_min = (float('inf'), None)
            # Any cell whose volume can meet the ball has its centre within
            # radius + h/2 + one diagonal slack; the cube is axis aligned, so
            # this bound is exact per axis.
            span = radius + HALF
            lo_i = np.floor((p - span) / CELL - 0.5).astype(int)
            hi_i = np.ceil((p + span) / CELL + 0.5).astype(int)
            for ix in range(lo_i[0], hi_i[0] + 1):
                for iy in range(lo_i[1], hi_i[1] + 1):
                    for iz in range(lo_i[2], hi_i[2] + 1):
                        c = (float(ix) * CELL, float(iy) * CELL, float(iz) * CELL)
                        if c in free:
                            continue
                        cc = np.array(c)
                        d = point_box_distance(p, cc - HALF, cc + HALF)
                        if d <= radius + 1e-12:
                            near += 1
                            cells.add(c)
                            if d < frame_min[0]:
                                frame_min = (d, [round(v, 4) for v in c])
                            if c in occ:
                                near_occ = True
                            if d > worst[0]:
                                worst = (d, [i, [round(v, 4) for v in c]])
            if frame_min[0] < closest[0]:
                closest = (frame_min[0], [i, frame_min[1]])
            if near:
                fail += 1
                certs.add(j)
                if near_occ:
                    occ_fail += 1
                if first is None:
                    first = i
        out[label] = dict(
            frames_tested=int((fidx >= 0).sum()),
            failing_frames=int(fail),
            occupied_frames=int(occ_fail),
            affected_certificates=int(len(certs)),
            first_failing_frame=first,
            unique_unknown_cells=len(cells),
            min_distance_m=round(closest[0], 6),
            min_distance_record=closest[1],
            max_distance_m=round(worst[0], 6),
            max_distance_record=worst[1],
        )
    print(rel, out)
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = [scan(rel) for rel in CASES if (ROOT / rel / 'evidence.jsonl').exists()]
    totals = {'frames_tested': sum(r['eps0']['frames_tested'] for r in rows)}
    for lab in ['eps0', 'eps015', 'eps208', 'eps400', 'eps1200']:
        totals[lab + '_failing_frames'] = sum(r[lab]['failing_frames'] for r in rows)
        totals[lab + '_occupied_frames'] = sum(r[lab]['occupied_frames'] for r in rows)
        totals[lab + '_affected_certificates'] = sum(r[lab]['affected_certificates'] for r in rows)
    (OUT / 'summary.json').write_text(json.dumps(dict(
        schema='frame_volume_containment_v1',
        grid_m=CELL, body_radius_m=RENV,
        geometry='point-to-closed-AABB at frame samples; a frame fails if any non-free cube is within radius',
        runs=rows, totals=totals), indent=1), encoding='utf-8')
    print('totals', totals)


if __name__ == '__main__':
    main()
