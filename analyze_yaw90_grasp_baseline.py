from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parent/'results/yaw90_grasp_v1'

def main():
    rows=[json.loads((ROOT/f'demonstrations/seed_{s}/summary.json').read_text()) for s in range(1500,1512)]
    assert len(rows)==12
    result=dict(trials=12,combined_pass=sum(r['combined_pass'] for r in rows),
        minimum_lift_mm=min(r['lift_min_mm'] for r in rows),maximum_contact_force_N=max(r['peak_contact_force_N'] for r in rows),
        maximum_hold_slip_mm=max(r['relative_downward_slip_max_mm'] for r in rows),
        maximum_lift_hold_slip_mm=max(r['lift_hold_slip_max_mm'] for r in rows),
        maximum_height_tracking_error_mm=max(r['lift_hold_height_error_max_mm'] for r in rows),
        maximum_tilt_deg=max(r['lift_hold_tilt_max_deg'] for r in rows),maximum_saturation_pct=max(r['saturation_pct'] for r in rows),
        minimum_bilateral_contact_pct=min(r['bilateral_contact_pct'] for r in rows),jitter_xy_m=.003,
        physical_constraints='no attachments, collision toggles, object resets or kinematic payload',
        neural_policy_started=False)
    (ROOT/'baseline_summary.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    a=np.load(ROOT/'gui/data.npz')['data'];b=a[np.isin(a[:,1],[2,3,4])];t=b[:,0]-b[0,0]
    fig,ax=plt.subplots(3,1,figsize=(9,8),layout='constrained')
    ax[0].plot(t,b[:,15:17]);ax[0].axhline(4,ls=':',color='red');ax[0].set(ylabel='Jaw contact [N]')
    ax[1].plot(t,(b[:,4]-a[0,4])*1000);ax[1].set(ylabel='Payload lift [mm]')
    ax[2].plot(t,(b[:,13]-b[:,24])*1000);ax[2].axhspan(-5,5,color='green',alpha=.1);ax[2].set(ylabel='UAV z-reference [mm]',xlabel='Time from closure [s]')
    for x in ax:x.grid(alpha=.2)
    fig.savefig(ROOT/'baseline_contact_lift_height.png',dpi=160)
    print(json.dumps(result))

if __name__=='__main__':main()
