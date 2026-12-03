"""Per-interval certificate ledger for the exact late-strict branch (r38).

Every certified prospective query in the branch is treated as a permit whose
control interval runs to the next query.  For each interval we record:

* the exact stop sweep the predicate actually checked (cells, labels, verdict),
* the body cells at the query instant and whether they intersect that sweep,
* the map version used (frame index of the last applied delta),
* the executed body cells over the interval, including every frame without
  complete known-free coverage,
* the interval length in frames and seconds.

This separates "what was checked" from "what was then executed", which the
r37 full-flight audit alone did not log.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT))
import exact_geometry as eg  # noqa: E402

CELL = .75
RADIUS = .433
RUN = ROOT / 'results/geometry_branch_r37/exact/visible_exact_late_strict_r37'
OUT = ROOT / 'results/certificate_ledger_r38'


def key(points):
    return {(float(p[0]), float(p[1]), float(p[2])) for p in points}


def cells_around(points, free, occupied):
    centres = eg.candidate_centres(np.asarray(points, float), RADIUS, CELL)
    out = []
    half = CELL / 2.0
    for c in centres:
        k = (float(c[0] * CELL), float(c[1] * CELL), float(c[2] * CELL))
        d = eg.polyline_box_distance(np.asarray(points, float),
                                     c * CELL - half, c * CELL + half)
        if d <= RADIUS + 1e-9:
            out.append((k, float(d), 'occupied' if k in occupied else
                        'free' if k in free else 'unknown'))
    return out


def body_hits(points, free, occupied):
    cc = cells_around(points, free, occupied)
    return dict(cells=len(cc),
                unknown=sum(1 for _, _, lab in cc if lab == 'unknown'),
                occupied=sum(1 for _, _, lab in cc if lab == 'occupied'),
                keys=[list(k) for k, _, _ in cc],
                unknown_keys=[list(k) for k, _, lab in cc if lab == 'unknown'])


def certificate(q, free, occupied, direction):
    p = np.asarray(q['position'], float)
    speed = float(q['speed_m_s'])
    direction = direction / np.linalg.norm(direction)
    brake = float(q['brake_m'])
    look = float(q['lookahead_s'])
    stations = int(q['stations']) - 1
    start = p + direction * speed * look
    pred = np.asarray([start + direction * (brake * i / stations)
                       for i in range(stations + 1)])
    cc = cells_around(pred, free, occupied)
    return dict(cells=len(cc),
                unknown=sum(1 for _, _, lab in cc if lab == 'unknown'),
                occupied=sum(1 for _, _, lab in cc if lab == 'occupied'),
                keys=[list(k) for k, _, _ in cc],
                labels=[lab for _, _, lab in cc])


def main():
    ev = [json.loads(x) for x in (RUN / 'evidence.jsonl').read_text(encoding='utf-8').splitlines()
          if x.strip()]
    flight = np.load(RUN / 'flight.npy').astype(float)
    deltas = []
    for d in ev:
        if d.get('kind') != 'map_delta':
            continue
        p = np.asarray(d['position'], float)
        i = int(np.argmin(np.linalg.norm(flight - p, axis=1)))
        if np.linalg.norm(flight[i] - p) > 1e-6:
            raise ValueError(f'unanchored delta {d["sample"]}')
        deltas.append((i, d))
    deltas.sort(key=lambda t: t[0])

    queries = [q for q in ev if q.get('kind') == 'prospective_check'
               and q['sample'] >= 450]
    queries.sort(key=lambda q: q['sample'])
    first_bad = next((i for i, q in enumerate(queries)
                      if q['verdict'] != 'certified'), len(queries))
    live = queries[:first_bad]
    if len(live) < 2:
        raise SystemExit('not enough certified intervals')

    free, occ = set(), set()
    di = 0
    last_delta_frame = -1
    current = None
    rows = []
    qmap = {q['sample']: q for q in queries}
    stops = [q['sample'] for q in live]
    end_frame = (queries[first_bad]['sample'] if first_bad < len(queries)
                 else stops[-1] + 1)

    for f in range(0, end_frame + 1):
        while di < len(deltas) and deltas[di][0] <= f:
            d = deltas[di][1]
            free -= key(d['removed_free'])
            free |= key(d['added_free'])
            occ -= key(d['removed_occupied'])
            occ |= key(d['added_occupied'])
            last_delta_frame = di
            di += 1

        if current is not None and f > current['sample'] and (
                f in qmap or f == end_frame):
            current['end_sample'] = f
            current['interval_s'] = (f - current['sample']) / 60.
            current = None

        if f in qmap and qmap[f]['verdict'] == 'certified' and current is None:
            q = qmap[f]
            seg = flight[f] - flight[f - 1]
            direction = seg if np.linalg.norm(seg) > 0 else np.asarray([0., -1., 0.])
            cert = certificate(q, free, occ, direction)
            body = body_hits(np.asarray([flight[f], flight[f]]), free, occ)
            cert_keys = {tuple(k) for k in cert['keys']}
            body_keys = {tuple(k) for k in body['keys']}
            current = dict(
                sample=f,
                time_s=float(q['effective_sim_time_s']),
                query_verdict=q['verdict'],
                query_cells=int(q['cells']),
                query_unknown=int(q['unknown_cells']),
                query_occupied=int(q['occupied_cells']),
                certificate=cert,
                body_at_query=body,
                body_cells_in_certificate=len(body_keys & cert_keys),
                body_unknown_in_certificate=len(
                    {(tuple(k) for k in body['unknown_keys'])} & cert_keys),
                map_version_frame=f,
                last_delta_frame=last_delta_frame,
                executed_frames=0,
                uncovered_frames=0,
                unknown_cell_frames=0,
                occupied_cell_frames=0,
                max_unknown=0,
                first_uncovered_offset=None,
                last_uncovered_offset=None,
            )
            rows.append(current)

        if current is not None and f > current['sample']:
            pts = np.asarray([flight[f - 1], flight[f]])
            hits = body_hits(pts, free, occ)
            current['executed_frames'] += 1
            if hits['unknown'] or hits['occupied']:
                current['uncovered_frames'] += 1
                off = f - current['sample']
                if current['first_uncovered_offset'] is None:
                    current['first_uncovered_offset'] = off
                current['last_uncovered_offset'] = off
            current['unknown_cell_frames'] += hits['unknown']
            current['occupied_cell_frames'] += hits['occupied']
            current['max_unknown'] = max(current['max_unknown'], hits['unknown'])

    for r in rows:
        r['uncovered_fraction'] = (r['uncovered_frames'] / r['executed_frames']
                                   if r['executed_frames'] else None)
        r['body_cells_at_query_not_in_certificate'] = (
            len(r['body_at_query']['keys']) - r['body_cells_in_certificate'])
        r['all_body_cells_outside_certificate'] = r['body_cells_in_certificate'] == 0

    cert_cells = [r['query_cells'] for r in rows]
    out = dict(
        schema='certificate_interval_ledger_v1',
        branch='exact_late_strict',
        certified_queries=len(rows),
        first_sample=rows[0]['sample'],
        last_sample=rows[-1]['sample'],
        total_executed_frames=sum(r['executed_frames'] for r in rows),
        total_uncovered_frames=sum(r['uncovered_frames'] for r in rows),
        intervals_with_uncovered=sum(1 for r in rows if r['uncovered_frames']),
        intervals_all_body_cells_outside_certificate=sum(
            1 for r in rows if r['all_body_cells_outside_certificate']),
        queries_body_unknown_at_query=sum(
            1 for r in rows if r['body_at_query']['unknown']),
        query_cells_min=min(cert_cells),
        query_cells_max=max(cert_cells),
        final_query=queries[first_bad] if first_bad < len(queries) else None,
        rows=rows,
        note=('each row is one issued CLEAR permit; its interval ends at the next '
              'query, so the executed frames are precisely those the permit governed'),
    )
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'ledger.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
    compact = {k: v for k, v in out.items() if k != 'rows'}
    print(json.dumps(compact, indent=2))
    for r in rows[:5] + rows[-3:]:
        print(r['sample'], r.get('end_sample'), r['query_cells'],
              r['body_at_query']['unknown'], r['body_cells_in_certificate'],
              r['uncovered_frames'], r['executed_frames'],
              r['first_uncovered_offset'], r['last_uncovered_offset'])


if __name__ == '__main__':
    main()
