"""Round-13 audit: (1) phase split of corridor-through-barrier CLEARs, (2) how much
of the envelope is left unverified, (3) counterfactual ablation that restores the
barrier's false-free labels to unknown and re-runs the gate offline."""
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
FIRST_CONTACT, LAST_CONTACT = 3615, 5241


def in_box(c):
    c = np.asarray(c, dtype=float)
    return bool(np.all(c >= LO - 1e-6) and np.all(c <= HI + 1e-6))


def corridor_cells(pos, tgt, horizon):
    pos = np.asarray(pos, float)
    delta = np.asarray(tgt, float) - pos
    d = float(np.linalg.norm(delta))
    endpoint = pos + delta * (horizon / max(d, 1e-9))
    centers = np.linspace(pos, endpoint, max(2, int(horizon / .2) + 1))
    return {tuple(np.round(p / CELL) * CELL) for p in centers}


def phase(sample):
    if sample < FIRST_CONTACT:
        return 'pre'
    if sample <= LAST_CONTACT:
        return 'in'
    return 'post'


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
    rows = [x for x in replay(run) if 'target' in x[0]]
    print('=' * 76)
    print(run, ' queries:', len(rows))

    # --- (1) phase split of every query whose corridor enters the box ----------
    print('\n[1] corridor-through-barrier queries by phase')
    buck = {}
    for r, free, occ in rows:
        g = guarded_motion_evidence(r['position'], r['target'], r['velocity'], occ, free)
        cor = corridor_cells(r['position'], r['target'], g['horizon_m'])
        if not [c for c in cor if in_box(c)]:
            continue
        b = buck.setdefault(phase(r['sample']), dict(n=0, clear=0, blocked=0, undecidable=0,
                                                     all_free=0, samples=[]))
        b['n'] += 1
        b[r['verdict']] += 1
        b['samples'].append(r['sample'])
        if all(c in free and c not in occ for c in cor):
            b['all_free'] += 1
    for p in ('pre', 'in', 'post'):
        if p in buck:
            b = buck[p]
            print('  %-4s n=%3d  clear=%3d  undecidable=%2d  blocked=%2d  corridor wholly '
                  'known-free=%3d  samples %d-%d'
                  % (p, b['n'], b['clear'], b['undecidable'], b['blocked'], b['all_free'],
                     min(b['samples']), max(b['samples'])))

    # --- (2) unverified ring: envelope unknown cells outside the corridor -------
    print('\n[2] envelope cells this rule does not certify (unverified ring)')
    ring = [guarded_motion_evidence(r['position'], r['target'], r['velocity'], o, f)['unverified']
            for r, f, o in rows]
    ring = np.asarray(ring)
    print('  queries with unverified>0: %d / %d   mean %.1f  max %d'
          % (int((ring > 0).sum()), len(ring), ring.mean(), ring.max()))
    clear_rows = [(r, f, o) for r, f, o in rows if r['verdict'] == 'clear']
    ring_c = np.asarray([guarded_motion_evidence(r['position'], r['target'], r['velocity'], o, f)
                         ['unverified'] for r, f, o in clear_rows])
    print('  among %d CLEAR: unverified>0 in %d, mean %.1f, max %d'
          % (len(clear_rows), int((ring_c > 0).sum()), ring_c.mean(), ring_c.max()))

    # --- (3) counterfactual: barrier false-free -> unknown ---------------------
    print('\n[3] ablation: barrier free labels -> unknown, verdict recomputed')
    flips = []
    for r, f, o in rows:
        f2 = {c for c in f if not in_box(c)}
        if not {c for c in f if in_box(c)}:
            continue
        g2 = guarded_motion_evidence(r['position'], r['target'], r['velocity'], o, f2)
        if r['verdict'] == 'clear' and g2['verdict'] != 'clear':
            flips.append((r, g2))
    print('  queries that relied on barrier free labels: %d ; verdict flips: %d'
          % (sum(1 for r, f, o in rows if {c for c in f if in_box(c)}), len(flips)))
    if flips:
        r0, g0 = flips[0]
        cor = corridor_cells(r0['position'], r0['target'], g0['horizon_m'])
        print('  first flip: sample=%d phase=%s pos=%s v=%.3f horizon=%.3f verdict->%s '
              '(corridor_unknown %d, envelope_occupied %d)'
              % (r0['sample'], phase(r0['sample']), np.round(r0['position'], 2).tolist(),
                 float(np.linalg.norm(r0['velocity'])), g0['horizon_m'], g0['verdict'],
                 g0['corridor_unknown'], g0['occupied']))
        print('  first flip corridor box cells:', sorted(c for c in cor if in_box(c)))
        print('  frames before first contact: %d (%.2f s)'
              % (FIRST_CONTACT - r0['sample'], (FIRST_CONTACT - r0['sample']) / 60.))
    per = {}
    for r, _ in flips:
        per[phase(r['sample'])] = per.get(phase(r['sample']), 0) + 1
    print('  flips by phase:', per)
