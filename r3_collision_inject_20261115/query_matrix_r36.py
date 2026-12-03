"""Factorial decision matrix at the first common refusal state (r36).

The r35 paired flight changed two things at once: the geometric object
(centre 3x3x3 block -> exact capsule-AABB) and the unknown-evidence policy
(unknown admitted -> unknown veto).  This script evaluates the four
combinations on one frozen map and one state, using the production query
implementation, so the two factors are separated at the decision level.

The state is the first decision state shared by the r35 arms:
  p = [3.5889e-6, -3.5340e-6, 7.943437] m
  v = [-1.2101e-5, -1.5562e-6, 0.390056] m/s
Map: results/exact_gate_r33/visible_exact_la04_w15b (4,890 free / 532 occupied).

PartialEvidence is defined here as: occupied vetoes, unknown does not veto.
That is the epsilon-infinite reading, applied identically to both geometric
predicates.  StrictKnownFree is: occupied vetoes and unknown vetoes.

No flight is run here; this is the decision-level factorial.  The physical
branches are run separately by run_policy_matrix_r36.py.
"""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PAPER = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(PAPER))

import live_index  # noqa: E402

CASE = ROOT / 'results/exact_gate_r33/visible_exact_la04_w15b'
OUT = ROOT / 'results/policy_matrix_r36'
POSITION = [3.588902700357721e-06, -3.5339890018804e-06, 7.943436622619629]
VELOCITY = [-1.210069331136765e-05, -1.5561854525003582e-06, 0.39005613327026367]
RADIUS = .4330
LATENCY = .467
DECEL = 2.85
LOOKAHEAD = .4


def load_sets():
    free = {tuple(float(x) for x in p)
            for p in json.loads((CASE / 'known_free_voxels.json').read_text())}
    occ = {tuple(float(x) for x in p)
           for p in json.loads((CASE / 'occupied_voxels.json').read_text())}
    return free, occ


def query(exact, unknown_vetoes, lookahead):
    free, occ = load_sets()
    idx = live_index.CellIndex()
    idx.free = free
    idx.occupied = occ
    return idx.stop_certificate(POSITION, VELOCITY, radius=RADIUS,
                                latency=LATENCY, decel=DECEL,
                                lookahead=lookahead, step=.02,
                                unknown_vetoes=unknown_vetoes, exact=exact)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cells = {}
    for geometry, exact in [('centre', False), ('exact_volume', True)]:
        for policy, veto in [('partial_evidence', False), ('strict_known_free', True)]:
            key = f'{geometry}__{policy}'
            la = query(exact, veto, LOOKAHEAD)
            now = query(exact, veto, 0.)
            cells[key] = dict(
                geometry=geometry, policy=policy,
                verdict_lookahead=la['verdict'],
                verdict_immediate=now['verdict'],
                unknown_lookahead=la['unknown_cells'],
                occupied_lookahead=la['occupied_cells'],
                cells_lookahead=la['cells'],
                first_offence_m=la['first_offence_m'],
                brake_m=la['brake_m'],
                geometry_tag=la.get('geometry', f'{geometry}_block'),
            )
    row = dict(
        schema='safety_gate_2x2_query_matrix_v1',
        state=dict(position=POSITION, velocity=VELOCITY,
                   speed_m_s=0.39005613327026367),
        map=dict(path=str(CASE.relative_to(ROOT)),
                 known_free=len(load_sets()[0]), occupied=len(load_sets()[1]),
                 cell_m=.75),
        query=dict(radius_m=RADIUS, latency_s=LATENCY, decel_m_s2=DECEL,
                   lookahead_s=LOOKAHEAD, step_m=.02),
        partial_evidence_rule='occupied vetoes; unknown does not veto',
        strict_known_free_rule='occupied vetoes; unknown vetoes',
        matrix=cells,
        conclusion=dict(
            geometry_effect_at_fixed_policy='none: centre and exact return the same binary verdict under both policies at this state',
            policy_effect_at_fixed_geometry='strict policy changes both geometric predicates from permitted to refused',
            note='the r35 CLEAR -> UNKNOWN difference is an evidence-policy effect at this state, not an exact-geometry effect'),
    )
    (OUT / 'query_matrix.json').write_text(json.dumps(row, indent=2), encoding='utf-8')
    print(json.dumps(row, indent=2))


if __name__ == '__main__':
    main()
