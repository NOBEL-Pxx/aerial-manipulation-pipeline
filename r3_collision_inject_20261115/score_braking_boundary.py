"""Score the pre-registered grid, including post-halt contacts and input timing."""
import json
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parent.parent
OUT=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else ROOT/'results/braking_boundary_20261120'
def main():
    protocol=json.loads((OUT/'PREREG.json').read_text());scores=[]
    for speed,distance in protocol['cases']:
        name=f'v{speed:.2f}_d{distance:.2f}';d=OUT/name
        if not (d/'global_frames.jsonl').exists():continue
        rows=[json.loads(x) for x in (d/'global_frames.jsonl').read_text().splitlines()]
        p=json.loads((d/'contact_probe.json').read_text())
        events=[json.loads(x) for x in (d/'evidence.jsonl').read_text().splitlines()]
        triggers=[r for r in events if r['kind']=='audit_refusal_trigger']
        assert len(triggers)==1
        trigger=triggers[0]
        i=next(i for i,r in enumerate(rows) if r['guard_wait']>0)
        h=next(i for i,r in enumerate(rows) if r['phase']=='post_halt_settle')
        anchor=np.asarray(rows[i]['requested_ref']);last=rows[-1]
        assert len(rows)==p['polled_frames'] and len(rows)-h==300
        assert all(b['frame']==a['frame']+1 for a,b in zip(rows,rows[1:]))
        positions=np.array([r['position'] for r in rows])
        lo=np.array([7.529372469169174,-26.968663964602037,8.])-np.array([2.5,2.5,4.]);hi=lo+np.array([5.,5.,8.])
        ds=np.linalg.norm(np.maximum(np.maximum(lo-positions,positions-hi),0),axis=1)
        tp=np.array(trigger['position']);normal=tp-np.clip(tp,lo,hi)
        normal/=max(np.linalg.norm(normal),1e-12)
        approach=float(-np.dot(trigger['velocity'],normal))
        increments=np.diff([0]+[r['contact_frames'] for r in rows])
        error=float(np.linalg.norm(np.array(last['position'])-anchor));final_speed=float(np.linalg.norm(last['velocity']))
        drift=float(np.linalg.norm(np.array([r['requested_ref'] for r in rows[i:]])-anchor,axis=1).max())
        assert drift==0.
        row=dict(case=name,reference_speed_m_s=speed,threshold_center_m=distance,
            actual_refusal_center_m=trigger['actual_center_m'],actual_approach_speed_m_s=approach,
            actual_speed_m_s=float(np.linalg.norm(trigger['velocity'])),first_refusal_frame=rows[i]['frame'],
            task_contacts=int(increments[:h].sum()),post_halt_contacts=int(increments[h:].sum()),
            full_contacts=p['unique_contact_poll_frames'],min_center_m=float(ds.min()),
            final_anchor_error_m=error,final_speed_m_s=final_speed,anchor_drift_m=drift,
            passed=p['unique_contact_poll_frames']==0 and error<=.05 and final_speed<=.02)
        assert row['task_contacts']+row['post_halt_contacts']==row['full_contacts']
        scores.append(row)
    boundaries=[]
    for speed in sorted({r['reference_speed_m_s'] for r in scores}):
        group=[r for r in scores if r['reference_speed_m_s']==speed]
        passes=[r['threshold_center_m'] for r in group if r['passed']]
        failures=[r['threshold_center_m'] for r in group if not r['passed']]
        boundaries.append(dict(reference_speed_m_s=speed,tested_pass_distances=passes,
            tested_fail_distances=failures,smallest_tested_pass=min(passes) if passes else None,
            largest_tested_failure=max(failures) if failures else None))
    (OUT/'score.json').write_text(json.dumps(scores,indent=2))
    (OUT/'tested_boundary.json').write_text(json.dumps(boundaries,indent=2))
    if scores:
        fig,ax=plt.subplots(figsize=(8,5))
        for row in scores:
            ax.scatter(row['actual_approach_speed_m_s'],row['actual_refusal_center_m'],
                c='green' if row['passed'] else 'red',s=130,marker='o' if row['passed'] else 'x')
            ax.annotate(str(row['full_contacts'])+' contact frames',
                (row['actual_approach_speed_m_s'],row['actual_refusal_center_m']),xytext=(5,5),textcoords='offset points',fontsize=8)
        ax.set_xlabel('Measured approach speed at refusal (m/s)')
        ax.set_ylabel('Measured center-to-box distance at refusal (m)')
        ax.set_title('Frozen fixed-anchor stop | 0.2 s command delay | one seed\nGreen: all criteria pass; red: fail; no interpolation guarantee')
        ax.grid(alpha=.25);fig.tight_layout();fig.savefig(OUT/'tested_boundary.png',dpi=180)
    print(json.dumps(scores,indent=2))
if __name__=='__main__':main()
