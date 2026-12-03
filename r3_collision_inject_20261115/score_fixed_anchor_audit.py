"""Score delay and fixed-anchor runs without omitting post-halt physics."""
import json
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/fixed_anchor_audit_20261120'
def main():
    protocol=json.loads((OUT/'PREREG.json').read_text())
    scores=[]
    for name,*_ in protocol['cases']:
        d=OUT/name
        if not (d/'global_frames.jsonl').exists():continue
        rows=[json.loads(x) for x in (d/'global_frames.jsonl').read_text().splitlines()]
        p=json.loads((d/'contact_probe.json').read_text())
        assert len(rows)==p['polled_frames']
        assert all(b['frame']==a['frame']+1 for a,b in zip(rows,rows[1:]))
        h=next(i for i,r in enumerate(rows) if r['phase']=='post_halt_settle')
        first=next(i for i,r in enumerate(rows) if r['guard_wait']>0)
        # Position anchor is latched before first refused physics tick.
        anchor=np.asarray(rows[first]['requested_ref'])
        positions=np.array([r['position'] for r in rows])
        lo=np.array([7.529372469169174,-26.968663964602037,8.])-np.array([2.5,2.5,4.])
        hi=lo+np.array([5.,5.,8.])
        distance=np.linalg.norm(np.maximum(np.maximum(lo-positions,positions-hi),0),axis=1)
        increments=np.diff([0]+[r['contact_frames'] for r in rows])
        final_error=float(np.linalg.norm(positions[-1]-anchor))
        final_speed=float(np.linalg.norm(rows[-1]['velocity']))
        anchor_drift=float(np.linalg.norm(np.array([r['requested_ref'] for r in rows[first:]])-anchor,axis=1).max())
        row=dict(case=name,first_refusal_frame=rows[first]['frame'],halt_frame=rows[h-1]['frame'],
                 first_contact_frame=p['first_contact_frame'],task_contacts=int(increments[:h].sum()),
                 settling_contacts=int(increments[h:].sum()),full_contacts=p['unique_contact_poll_frames'],
                 full_min_center_m=float(distance.min()),final_anchor_error_m=final_error,
                 final_speed_m_s=final_speed,requested_anchor_drift_m=anchor_drift,
                 settle_steps=len(rows)-h,
                 passed=p['unique_contact_poll_frames']==0 and final_error<=.05 and final_speed<=.02)
        assert row['task_contacts']+row['settling_contacts']==row['full_contacts']
        scores.append(row)
    (OUT/'score.json').write_text(json.dumps(scores,indent=2))
    print(json.dumps(scores,indent=2))
if __name__=='__main__':main()
