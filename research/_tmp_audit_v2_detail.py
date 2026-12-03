import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_20261119')
CELL = .75
BOX_C = np.array([7.529, -26.969, 8.000])
BOX_H = np.array([2.5, 2.5, 4.0])
LO, HI = BOX_C - BOX_H, BOX_C + BOX_H


def in_box(c):
    c = np.asarray(c, dtype=float)
    return bool(np.all(c >= LO - 1e-6) and np.all(c <= HI + 1e-6))


def replay(run):
    free, occ = set(), set()
    rows = []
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
            cells = [tuple(np.round(np.asarray(c) / CELL) * CELL) for c in r.get('sample_cells', ())]
            box = [c for c in cells if in_box(c)]
            st = [0, 0, 0]  # free, unknown, occupied
            for c in box:
                if c in occ:
                    st[2] += 1
                elif c in free:
                    st[0] += 1
                else:
                    st[1] += 1
            rows.append(dict(seq=r.get('sequence'), kind=k, sample=r.get('sample'),
                             verdict=r['verdict'], y=float(r['position'][1]),
                             x=float(r['position'][0]), horizon=r.get('horizon_m'),
                             cor=(r.get('corridor_free'), r.get('corridor_total'), r.get('corridor_unknown')),
                             unv=r.get('unverified'), box=len(box), st=st))
    return rows


for run in ('unseen_guarded', 'visible_guarded'):
    rows = replay(run)
    print('=' * 72)
    print(run)
    for r in rows:
        if r['verdict'] != 'clear':
            print('  NON-CLEAR: seq=%s sample=%s %-16s %-11s x=%.2f y=%.2f horizon=%.3f cor(free/tot/unk)=%s box_cells=%d free/unk/occ=%s'
                  % (r['seq'], r['sample'], r['kind'], r['verdict'], r['x'], r['y'],
                     r['horizon'] or 0, r['cor'], r['box'], r['st']))
    touched = [r for r in rows if r['box'] > 0]
    print('  touched queries: %d' % len(touched))
    # group by frame band
    contact = (3615, 5241) if run == 'unseen_guarded' else None
    if contact:
        inside = [r for r in touched if contact[0] <= r['sample'] <= contact[1]]
        before = [r for r in touched if r['sample'] < contact[0]]
        after = [r for r in touched if r['sample'] > contact[1]]
        for label, grp in (('before contact', before), ('during contact', inside), ('after contact', after)):
            if not grp:
                continue
            vr = {v: sum(1 for r in grp if r['verdict'] == v) for v in ('clear', 'blocked', 'undecidable')}
            allfree = sum(1 for r in grp if r['st'][0] > 0 and r['st'][1] == 0)
            print('  %-15s n=%3d verdicts=%s  all-box-cells-known-free=%d  y=[%.2f, %.2f]'
                  % (label, len(grp), vr, allfree, grp[0]['y'], grp[-1]['y']))
    print('  first touched query: sample=%s y=%.2f verdict=%s st=%s'
          % (touched[0]['sample'], touched[0]['y'], touched[0]['verdict'], touched[0]['st']))
    print('  last touched query:  sample=%s y=%.2f verdict=%s st=%s'
          % (touched[-1]['sample'], touched[-1]['y'], touched[-1]['verdict'], touched[-1]['st']))
    print()
