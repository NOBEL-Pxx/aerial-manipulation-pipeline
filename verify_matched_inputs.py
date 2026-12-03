"""Regenerate held-out candidate plans without any future physical states."""
from pathlib import Path
import json,numpy as np
from tool_kinematics import evaluate,jacobian
ROOT=Path(__file__).resolve().parent
def main():
    root=ROOT/'results/matched_causal_v4';fk=np.load(ROOT/'results/yaw90_kinematic_v3/fk_model.npz');rows=[]
    for seed in [1806,1807,1808]:
        p=root/f'seed_{seed}';s=json.loads((p/'schema.json').read_text());z=np.load(p/'pairs.npz');c=s['conditions'][40]
        home=np.array(c['home'])[:5];amp=np.array(c['amplitude']);freq=np.array(c['frequency']);phase=np.array(c['phase'])
        target=np.array([0.,0.,c['height']])+evaluate(home,fk['center'],fk['weights'])[0];maximum=0.
        for j in range(5):
            index=np.flatnonzero((z['metadata'][:,0]==40)&(z['metadata'][:,1]==j))[0];plan=[]
            def command(t):
                t=np.clip(t,0,1);q=home+amp*np.sin(np.pi*t)**2*np.sin(2*np.pi*freq*t+phase);q[j]=home[j];return q
            for i in range(60):
                t=i*(1/60);q=command(t).astype('float32') # collector target buffer dtype
                dq=(command(t+1e-5)-command(t-1e-5))/2e-5
                plan.append(np.r_[q,target-evaluate(q,fk['center'],fk['weights'])[0],-jacobian(q,fk['center'],fk['weights'])@dq])
            maximum=max(maximum,float(abs(np.array(plan)-z['cf_input'][index]).max()))
        assert maximum<1e-10
        rows.append(dict(seed=seed,heldout_config=40,five_clamps_plan_regeneration_error=maximum,uses_future_physical_state=False))
    (root/'plan_input_check.json').write_text(json.dumps(rows,indent=2),encoding='utf-8');print(json.dumps(rows))
if __name__=='__main__':main()
