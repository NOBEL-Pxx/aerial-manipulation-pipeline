import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_20261119')
CELL = .75
BOX_C = np.array([7.529, -26.969, 8.000])
BOX_H = np.array([2.5, 2.5, 4.0])
BOX_LO = BOX_C - BOX_H
BOX_HI = BOX_C + BOX_H


def in_box(c):
    c = np.asarray(c, dtype=float)
    return bool(np.all(c >= BOX_LO - 1e-6) and np.all(c <= BOX_HI + 1e-6))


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
            box_cells = [c for c in cells if in_box(c)]
            state = {'free': 0, 'occ': 0, 'unknown': 0}
            for c in box_cells:
                if c in occ:
                    state['occ'] += 1
                elif c in free:
                    state['free'] += 1
                else:
                    state['unknown'] += 1
            rows.append(dict(kind=k, sample=r.get('sample'), verdict=r['verdict'],
                             pos=np.asarray(r['position'], dtype=float),
                             horizon=r.get('horizon_m'), cor_tot=r.get('corridor_total'),
                             cor_free=r.get('corridor_free'), cor_unk=r.get('corridor_unknown'),
                             unv=r.get('unverified'), env=len(cells), box_n=len(box_cells),
                             box_state=state))
    return rows


for run in ('visible_guarded', 'unseen_guarded'):
    rows = replay(run)
    q = [r for r in rows]
    print('=' * 70)
    print(run, 'queries+rechecks:', len(q))
    kinds = {}
    for r in q:
        kinds[r['kind']] = kinds.get(r['kind'], 0) + 1
    print('kinds:', kinds)
    print('verdicts:', {v: sum(1 for r in q if r['verdict'] == v) for v in ('clear', 'blocked', 'undecidable')})
    print('queries whose envelope touches the box:',
          sum(1 for r in q if r['box_n'] > 0))
    touched = [r for r in q if r['box_n'] > 0]
    if touched:
        print('  verdicts of touched queries:',
              {v: sum(1 for r in touched if r['verdict'] == v) for v in ('clear', 'blocked', 'undecidable')})
        print('  box-cell state (free/unknown/occupied) of touched queries:')
        for r in touched[:6] + touched[-6:]:
            print('   seq-sample %s %-12s %-9s horizon=%s cor=%s/%s box_cells=%d free/unk/occ=%d/%d/%d'
                  % (r['sample'], r['kind'], r['verdict'], round(r['horizon'] or 0, 3),
                     r['cor_free'], r['cor_tot'], r['box_n'],
                     r['box_state']['free'], r['box_state']['unknown'], r['box_state']['occ']))
    print('  clear queries with box cells that are FREE in the map:',
          sum(1 for r in touched if r['verdict'] == 'clear' and r['box_state']['free'] > 0))
    print('  clear queries with box cells all KNOWN-FREE (no unknown):',
          sum(1 for r in touched if r['verdict'] == 'clear' and r['box_state']['unknown'] == 0
              and r['box_state']['free'] > 0))
    print('  min y over all queries: %.3f (box front face y=-24.469)' % min(r['pos'][1] for r in q))
    print('  horizon_m range: %.3f - %.3f' % (min(r['horizon'] for r in q if r['horizon']),
                                             max(r['horizon'] for r in q if r['horizon'])))
    print()
