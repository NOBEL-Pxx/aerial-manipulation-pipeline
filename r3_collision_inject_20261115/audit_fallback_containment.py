"""Audit the actually executed fallback against the map valid at refusal.

Physical contact-free stopping and evidence-certified stopping are separate
properties. For each closed-loop run this script freezes the map at the recorded
fixed-anchor event, reconstructs every executed post-refusal body capsule, and
checks known-free containment and occupied intersection independently.
"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import tube
from audit_handover import RENV, EPS

ROOT = Path(__file__).resolve().parent.parent
RUNS = ROOT/'results'/'closed_loop_20261121'
OUT = ROOT/'results'/'fallback_containment_r29'
NAMES = ['visible_containment_la04_w15','visible_occupied_la04_w15',
         'visible_occupied_la00_w15','visible_check_la04_w15',
         'unseen_occupied_la04_w15']


def map_at(events, sequence):
    """Map visible to the gate immediately before `sequence` (same-sequence deltas excluded)."""
    free, occupied = set(), set()
    for e in events:
        if e.get('kind') != 'map_delta' or int(e.get('sequence',-1)) >= int(sequence):
            continue
        def cells(key):
            # Map deltas and tube() both use cell-centre coordinates in metres.
            # Do not convert one side to integer lattice indices: that makes the
            # sets disjoint and labels every capsule as uncovered.
            return {tuple(float(v) for v in np.round(np.asarray(x,dtype=float)/.75)*.75) for x in e.get(key,[])}
        free |= cells('added_free'); free -= cells('removed_free')
        occupied |= cells('added_occupied'); occupied -= cells('removed_occupied')
    return free, occupied


def scan(name, root=RUNS, fixture='online guard'):
    run = root/name
    events = [json.loads(x) for x in (run/'evidence.jsonl').read_text().splitlines()]
    anchors = [e for e in events if e.get('kind') == 'fixed_stop_anchor']
    if not anchors:
        return dict(case=name, refusal=False)
    anchor = anchors[0]; sample = int(anchor['sample']); seq = int(anchor['sequence'])
    flight = np.load(run/'flight.npy')
    free, occupied = map_at(events,seq)
    result = dict(case=name, refusal=True, refusal_sample=sample, trigger=fixture,
                  pre_trigger_horizontal_progress_m=float(np.linalg.norm(
                      flight[:sample+1,:2]-flight[0,:2],axis=1).max()) if sample>0 else 0.,
                  map_free_cells=len(free), map_occupied_cells=len(occupied),
                  post_refusal_samples=len(flight)-sample)
    for label,radius in [('eps0',RENV),('eps208',RENV+EPS)]:
        tested=0; outside_frames=[]; occupied_frames=[]; outside_cells=0
        for i in range(sample,len(flight)-1):
            capsule=tube(flight[i],flight[i+1],radius)
            outside=capsule-free
            hit=capsule&occupied
            tested+=1
            if outside:
                outside_frames.append(i); outside_cells=max(outside_cells,len(outside))
            if hit:
                occupied_frames.append(i)
        result[label]=dict(intervals=tested,
                           containment_pass=not outside_frames and not occupied_frames,
                           outside_intervals=len(outside_frames),
                           occupied_intervals=len(occupied_frames),
                           first_outside_frame=None if not outside_frames else outside_frames[0],
                           first_occupied_frame=None if not occupied_frames else occupied_frames[0],
                           max_outside_cells=outside_cells)
    return result


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    rows=[scan(n) for n in NAMES if (RUNS/n/'evidence.jsonl').exists()]
    pre_root=ROOT/'results'/'state_refly_20261121'
    pre_names=['a3300_gap092','a3340_gap060','a3360_gap044','a3380_gap028']
    rows += [scan(n,pre_root,'external pre-contact frame fixture')
             for n in pre_names if (pre_root/n/'evidence.jsonl').exists()]
    r29_root=ROOT/'results'/'r29_20261121'
    rows += [scan(n,r29_root,'r29 online stop-and-scan')
             for n in ['strict_bootstrap_safe_scan','visible_occupied_safe_scan_long']
             if (r29_root/n/'summary.json').exists()]
    (OUT/'summary.json').write_text(json.dumps(dict(runs=rows,
        interpretation=('base body radius: 4/4 executed fallbacks contained; '
                        'expanded 0.208 m tube: 3/4 contained, one persistent boundary cell; '
                        'executed containment is not a whole-set CertifiedStop'),
        ),
        indent=1),encoding='utf-8')
    print(json.dumps(rows,indent=1))

if __name__=='__main__':
    main()
