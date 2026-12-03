"""Read-only attribution of the prospective envelope false-clear."""
import json,hashlib
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parent.parent
BASE=ROOT/'results/stop_prospective_20261121'
OUT=ROOT/'results/stop_false_clear_audit_20261122'
def load(name):
    d=BASE/name
    rows=[json.loads(x) for x in (d/'global_frames.jsonl').read_text().splitlines()]
    pre=json.loads((d/'prediction_before_brake.json').read_text())
    probe=json.loads((d/'contact_probe.json').read_text())
    i=next(i for i,r in enumerate(rows) if r['guard_wait']>0)
    anchor=np.array(pre['position']);lo,hi=np.array(pre['box']);normal=anchor-np.clip(anchor,lo,hi);normal/=np.linalg.norm(normal)
    rows=rows[i:];p=np.array([r['position'] for r in rows]);v=np.array([r['velocity'] for r in rows])
    t=(np.array([r['frame'] for r in rows])-pre['frame_before_step'])/60
    distance=np.linalg.norm(np.maximum(np.maximum(lo-p,p-hi),0),axis=1)
    advance=-(p-anchor)@normal
    return dict(rows=rows,p=p,v=v,t=t,distance=distance,advance=advance,pre=pre,probe=probe)
def main():
    OUT.mkdir(exist_ok=False)
    a=load('entry587_v0.70_d0.675');b=load('entry587_v0.70_d0.725')
    m=json.loads((ROOT/'results/stop_predictor_v1_20261121/model.json').read_text())
    pred=a['pre']['prediction'];peak=int(np.argmax(a['advance']))
    contacts=[r for r in a['probe']['events'] if r['sensor']=='body_contact']
    first=next(i for i,r in enumerate(a['rows']) if r['frame']==a['probe']['first_contact_frame'])
    contact_rows=[(i,r) for i,r in enumerate(a['rows']) if i==0 and r['contact_frames']>0 or i>0 and r['contact_frames']>a['rows'][i-1]['contact_frames']]
    point=pred['corrected_advance_m'];bound=pred['corrected_forward_bound_m'];risk=m['residual_risk_threshold_m']
    actual=float(a['advance'].max());free=float(b['advance'].max())
    result=dict(case='entry587_v0.70_d0.675',model_sha256=hashlib.sha256((ROOT/'results/stop_predictor_v1_20261121/model.json').read_bytes()).hexdigest(),
        prediction_frame=a['pre']['frame_before_step'],first_contact_frame=a['probe']['first_contact_frame'],
        first_contact_time_s=float(a['t'][first]),peak_time_s=float(a['t'][peak]),
        predicted_advance_m=point,predicted_forward_bound_m=bound,actual_max_advance_m=actual,
        actual_minus_point_m=actual-point,actual_minus_bound_m=actual-bound,
        sibling_uncensored_max_advance_m=free,sibling_free_minus_point_m=free-point,
        first_contact_center_distance_m=float(a['distance'][first]),
        contact_center_distances_m=[float(a['distance'][i]) for i,r in contact_rows],
        minimum_center_m=float(a['distance'].min()),risk_threshold_m=risk,
        predicted_point_remaining_margin_m=pred['initial_gap_m']-point-risk,
        predicted_bound_remaining_margin_m=pred['initial_gap_m']-bound-risk,
        actual_remaining_margin_using_old_risk_m=float(a['distance'].min())-risk,
        margin_applied_in_frozen_boolean=False,
        precontact_relative_position_difference_vs_sibling_max_m=float(np.linalg.norm((a['p']-a['pre']['position'])[:first]-(b['p']-b['pre']['position'])[:first],axis=1).max()),
        precontact_velocity_difference_vs_sibling_max_m_s=float(np.linalg.norm(a['v'][:first]-b['v'][:first],axis=1).max()),
        contact_events=contacts,contact_frames=a['probe']['unique_contact_poll_frames'],
        limitations=['no contact point/normal or collision pair','no per-frame quaternion in these logs',
                     'censored contact trajectory is not unimpeded dynamics ground truth'])
    (OUT/'audit.json').write_text(json.dumps(result,indent=2))
    fig,axes=plt.subplots(2,1,figsize=(10,7),sharex=True)
    axes[0].plot(a['t'],a['advance'],label='False-clear: measured advance')
    axes[0].plot(b['t'],b['advance'],label='Farther no-contact sibling: measured advance')
    axes[0].axhline(point,ls='--',label='Predicted advance')
    axes[0].axhline(bound,ls=':',label='Predicted bound (not used in Boolean)')
    axes[0].set_ylabel('Advance from refusal (m)')
    axes[1].plot(a['t'],a['distance'],label='Measured center-to-box distance')
    axes[1].axhline(risk,ls='--',color='red',label='Empirical risk threshold (not geometry)')
    for i,r in contact_rows:axes[1].scatter(a['t'][i],a['distance'][i],c='red',s=35)
    axes[1].set_ylabel('Center distance (m)');axes[1].set_xlabel('Seconds since pre-brake prediction')
    for ax in axes:
        ax.axvline(a['t'][first],ls=':',color='black',label='First contact');ax.grid(alpha=.25);ax.legend(fontsize=8)
    fig.tight_layout();fig.savefig(OUT/'false_clear_attribution.png',dpi=180)
    print(json.dumps({k:v for k,v in result.items() if k!='contact_events'},indent=2))
if __name__=='__main__':main()
