"""Query-level audit of the two-tier gate (v2): reproduce each verdict from the
logged map deltas, then check whether the certified corridor itself lies inside
the barrier volume. Also characterise the sustained-contact interval."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
from guarded_inspection_v2 import guarded_motion_evidence  # noqa: E402

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_20261119')
CELL = .75
BOX_C = np.array([7.529, -26.969, 8.000])
BOX_H = np.array([2.5, 2.5, 4.0])
LO, HI = BOX_C - BOX_H, BOX_C + BOX_H
BODY_R = 0.2505


def in_box(c):
    c = np.asarray(c, dtype=float)
    return bool(np.all(c >= LO - 1e-6) and np.all(c <= HI + 1e-6))


def corridor_cells(pos, tgt, vel, horizon):
    """Reproduce the corridor set exactly as guarded_inspection_v2 builds it."""
    pos = np.asarray(pos, float)
    delta = np.asarray(tgt, float) - pos
    d = float(np.linalg.norm(delta))
    endpoint = pos + delta * (horizon / max(d, 1e-9))
    centers = np.linspace(pos, endpoint, max(2, int(horizon / .2) + 1))
    return {tuple(np.round(p / CELL) * CELL) for p in centers}


def replay(run):
    free, occ = set(), set()
    out = []
    for line in open(ROOT / run / 'evidence.jsonl', encoding='utf-8'):
        if not line.strip():
            continue
        r = json.loads(line)
        k = r.get('kind')
        if k == 'map_delta':
            for c in r.get('added_free', ()):
                free.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
            for c in r.get('removed_free', ()):
                free.discard(tuple(np.round(np.asarray(c) / CELL) * CELL))
            for c in r.get('added_occupied', ()):
                occ.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
            for c in r.get('removed_occupied', ()):
                occ.discard(tuple(np.round(np.asarray(c) / CELL) * CELL))
        elif k in ('guarded_query', 'guarded_recheck'):
            out.append((r, set(free), set(occ)))
    return out


for run in ('visible_guarded', 'unseen_guarded'):
    rows = replay(run)
    print('=' * 74)
    print(run)
    mismatch = 0
    cor_in_box = []       # corridor intersects box
    cor_in_box_clear = []
    cor_all_free_in_box = []
    for r, free, occ in rows:
        if 'target' not in r:
            continue
        g = guarded_motion_evidence(r['position'], r['target'], r['velocity'], occ, free)
        if g['verdict'] != r['verdict']:
            mismatch += 1
        cor = corridor_cells(r['position'], r['target'], r['velocity'], g['horizon_m'])
        box_cor = [c for c in cor if in_box(c)]
        if box_cor:
            cor_in_box.append((r, g, box_cor, free, occ))
            if r['verdict'] == 'clear':
                cor_in_box_clear.append((r, g, box_cor, free, occ))
                if all(c in free and c not in occ for c in cor):
                    cor_all_free_in_box.append((r, g, box_cor, free, occ))
    print('  queries with target:', sum(1 for r, _, _ in rows if 'target' in r))
    print('  verdict mismatches vs logged map:', mismatch)
    print('  queries whose CERTIFIED CORRIDOR crosses the barrier volume: %d' % len(cor_in_box))
    print('    of those, verdict=clear: %d ; corridor wholly known-free: %d'
          % (len(cor_in_box_clear), len(cor_all_free_in_box)))
    if cor_all_free_in_box:
        s = cor_all_free_in_box[0][0]['sample']
        e = cor_all_free_in_box[-1][0]['sample']
        ys = [x[0]['position'][1] for x in cor_all_free_in_box]
        print('    sample range %s-%s   y range %.2f .. %.2f' % (s, e, min(ys), max(ys)))
        r0, g0, bc, fr, oc = cor_all_free_in_box[0]
        print('    first: sample=%s pos=%s verdict=%s corridor=%s box_cells=%s'
              % (r0['sample'], np.round(r0['position'], 2).tolist(), r0['verdict'],
                 sorted(g0['corridor_total'] for _ in [0]), bc))
    print()

    fl = np.load(ROOT / run / 'flight.npy')
    print('  flight frames:', len(fl))
    d = np.maximum(np.maximum(LO - fl[:, :3], fl[:, :3] - HI), 0)
    clear = np.linalg.norm(d, axis=1)
    touch = clear <= BODY_R + 0.01
    if touch.any():
        idx = np.where(touch)[0]
        sp = np.linalg.norm(np.diff(fl[:, :3], axis=0), axis=1) / 0.016667
        print('  contact frames: %d (%d..%d)  duration %.2f s'
              % (len(idx), idx[0], idx[-1], len(idx) / 60.)
        )
        cl = fl[idx[0]:idx[-1] + 1, :3]
        plen = float(np.sum(np.linalg.norm(np.diff(cl, axis=0), axis=1)))
        print('  path length during contact: %.3f m' % plen)
        print('  speed during contact: mean %.3f, max %.3f m/s; min clearance %.4f m'
              % (sp[idx[0]:idx[-1]].mean(), sp[idx[0]:idx[-1]].max(), clear[idx].min()))
        pre = sp[max(0, idx[0] - 60):idx[0]]
        print('  speed in the second before contact: mean %.3f, max %.3f m/s'
              % (pre.mean() if len(pre) else float('nan'), pre.max() if len(pre) else float('nan')))
        seg = fl[idx[0]:idx[-1] + 1, :3]
        print('  contact x range %.2f..%.2f  y range %.2f..%.2f'
              % (seg[:, 0].min(), seg[:, 0].max(), seg[:, 1].min(), seg[:, 1].max()))
