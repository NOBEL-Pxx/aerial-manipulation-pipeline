"""Compare frozen bounds on the same challenge; never fit to these labels."""
import json
from pathlib import Path
ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/pose_collision_challenge_20261203'

def main():
    rows = json.loads((OUT / 'score.json').read_text())
    variants = {}
    for name in ['arbitrary_rotation', 'prebrake_pose']:
        decisions = []
        for row in rows:
            pre = json.loads((OUT / row['case'] / 'pose_prediction_before_brake.json').read_text())
            support = 3**0.5 * .25 if name == 'arbitrary_rotation' else pre['pose_bound']['support_bound_m']
            required = pre['stop_prediction']['corrected_forward_bound_m'] + support + pre['collision_allowance_m']
            clear = pre['initial_gap_m'] > required
            collision = row['contact_frames'] > 0
            decisions.append(dict(case=row['case'],clear=clear,collision=collision,required_distance_m=required))
        positives = sum(d['collision'] for d in decisions)
        negatives = len(decisions)-positives
        variants[name] = dict(completed=len(decisions),collision_positives=positives,
            contact_free_negatives=negatives,dangerous_false_clear=sum(d['clear'] and d['collision'] for d in decisions),
            conservative_rejection=sum(not d['clear'] and not d['collision'] for d in decisions),
            decisions=decisions)
    (OUT / 'comparison.json').write_text(json.dumps(variants,indent=2),encoding='utf-8')
    print(json.dumps({k:{a:b for a,b in v.items() if a!='decisions'} for k,v in variants.items()},indent=2))
if __name__ == '__main__':
    main()
