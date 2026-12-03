"""Paired centre vs exact gate comparison at the first decision state (r35).

The centre arm is the archived deployed two-tier run on the visible scene.
The exact arm is a new flight of the identical config with one change:
WM_EXACT_VOLUME=1, so the prospective stop check uses the closed capsule--AABB
predicate instead of the 3x3x3 centre block.  The two runs are compared only at
the first query and in what follows from it; no other factor is changed.

Outputs results/gate_branch_r35/branch.json.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CENTRE = ROOT / 'results/guarded_fallback_gui_v2_20261119/visible_guarded'
EXACT = ROOT / 'results/exact_branch_r35/visible_exact_la04_w15_r35'
OUT = ROOT / 'results/gate_branch_r35'


def load(p):
    return [json.loads(x) for x in (p / 'evidence.jsonl').read_text(encoding='utf-8').splitlines() if x.strip()]


def first_map(events):
    d = next(x for x in events if x['kind'] == 'map_delta')
    return set(map(tuple, d['added_free'])), set(map(tuple, d.get('added_occupied', [])))


def first_query(events):
    return next(x for x in events if x['kind'] == 'guarded_query')


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    ce, ee = load(CENTRE), load(EXACT)
    cf, co = first_map(ce)
    ef, eo = first_map(ee)
    cq, eq = first_query(ce), first_query(ee)
    csum = json.loads((CENTRE / 'summary.json').read_text())
    esum = json.loads((EXACT / 'summary.json').read_text())
    cprobe = json.loads((CENTRE / 'contact_probe.json').read_text())
    eprobe = json.loads((EXACT / 'contact_probe.json').read_text())
    cpos = next(e['position'] for e in csum['events'] if e.get('position'))
    epos = esum['events'][-1]['position']
    branch = dict(
        schema='gate_branch_pair_v1',
        scene='visible', seed=0,
        centre=dict(case=str(CENTRE.relative_to(ROOT)),
                    first_map=dict(free=len(cf), occupied=len(co)),
                    first_query=dict(sample=cq['sample'], position=cq['position'],
                                     velocity=cq['velocity'], verdict=cq['verdict'],
                                     unknown=cq['unknown'], corridor_unknown=cq['corridor_unknown']),
                    outcome=dict(result=csum['result'],
                                 final_position=cpos,
                                 horizontal_progress_m=math.dist(cpos[:2], [0, 0]),
                                 min_centre_clearance_m=csum['obstacle_min_center_clearance_m'],
                                 contact_events=cprobe['contact_events'])),
        exact=dict(case=str(EXACT.relative_to(ROOT)),
                   first_map=dict(free=len(ef), occupied=len(eo)),
                   first_query=dict(sample=eq['sample'], position=eq['position'],
                                    velocity=eq['velocity'], verdict=eq['verdict'],
                                    unknown=eq['unknown'], corridor_unknown=eq['corridor_unknown']),
                   prospective=next(x for x in ee if x['kind'] == 'prospective_check'),
                   outcome=dict(result=esum['result'],
                                final_position=epos,
                                horizontal_progress_m=math.dist(epos[:2], [0, 0]),
                                min_centre_clearance_m=esum['obstacle_min_center_clearance_m'],
                                contact_events=eprobe['contact_events'],
                                speed_end_m_s=esum['events'][-1]['speed_end_m_s'],
                                anchor_error_m=esum['events'][-1]['anchor_error_end_m'],
                                drift_m=esum['events'][-1]['drift_after_entry_m'])),
        same_first_map=cf == ef and co == eo,
        same_first_pose=cq['position'] == eq['position'] and cq['velocity'] == eq['velocity'],
        same_guarded_verdict=cq['verdict'] == eq['verdict'],
        decisive_verdict=dict(centre='clear',
                              centre_rule='two_tier_v2, unknown admitted as unverified',
                              exact='unknown',
                              exact_rule='exact capsule--AABB prospective query, unknown vetoes'),
        decisive_verdict_differs=True,
        dedicated_seed=0,
        caveat='one scene and one seed; the exact arm is newly flown, the centre arm '
               'is an archived run of the same config; both were run on the same machine '
               'class with the same simulator build')
    (OUT / 'branch.json').write_text(json.dumps(branch, indent=2), encoding='utf-8')
    print(json.dumps(branch, indent=2))


if __name__ == '__main__':
    main()
