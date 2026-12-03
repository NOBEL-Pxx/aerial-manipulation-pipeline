import json,hashlib
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/fixed_anchor_audit_20261120'
names=[r[0] for r in json.loads((OUT/'PREREG.json').read_text())['cases']]
data={n:[json.loads(x) for x in (OUT/n/'global_frames.jsonl').read_text().splitlines()] for n in names}
checks=[]
for a,b in [('moving_anchor','fixed_anchor'),('delay02_original','fixed_anchor_delay02')]:
    i=next(i for i,r in enumerate(data[a]) if r['guard_wait']>0)
    j=next(i for i,r in enumerate(data[b]) if r['guard_wait']>0)
    assert i==j
    difference=max(float(np.max(np.abs(np.array([r[k] for r in data[a][:i]])-np.array([r[k] for r in data[b][:j]])))) for k in ['position','velocity','requested_ref','applied_ref'])
    checks.append(dict(pair=[a,b],pre_refusal_max_absolute_difference=difference,ticks_compared=i))
    assert difference==0.
(OUT/'paired_state_checks.json').write_text(json.dumps(checks,indent=2))
fig,axes=plt.subplots(3,1,figsize=(10,9),sharex=True)
lo=np.array([7.529372469169174,-26.968663964602037,8.])-np.array([2.5,2.5,4.]);hi=lo+np.array([5.,5.,8.])
for name,rows in data.items():
    i=next(i for i,r in enumerate(rows) if r['guard_wait']>0)
    rows=rows[i:];t=(np.array([r['frame'] for r in rows])-rows[0]['frame'])/60
    p=np.array([r['position'] for r in rows])
    axes[0].plot(t,np.linalg.norm(np.maximum(np.maximum(lo-p,p-hi),0),axis=1),label=name)
    axes[1].plot(t,np.linalg.norm(np.array([r['velocity'] for r in rows]),axis=1),label=name)
    axes[2].plot(t,[r['contact_frames'] for r in rows],label=name)
axes[0].axhline(.2505,color='red',ls='--',label='Directional reach proxy')
for a,label in zip(axes,['Center-to-box distance (m)','Measured speed (m/s)','Cumulative contact poll frames']):
    a.set_ylabel(label);a.grid(alpha=.25);a.axvline(3,color='black',ls=':',label='Task halt (~3 s)')
    a.legend(fontsize=8)
axes[-1].set_xlabel('Seconds since first refused physics step')
fig.tight_layout();fig.savefig(OUT/'fixed_anchor_comparison.png',dpi=180)
hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (OUT/'source_fixed').iterdir()}
(OUT/'source_amendment.json').write_text(json.dumps(dict(
    reason='Removed duplicate sample keyword from fixed_stop_anchor evidence call before either fixed-anchor case executed; no dynamics change',
    cases_using_source=['delay02_original','moving_anchor'],
    cases_using_source_fixed=['fixed_anchor','fixed_anchor_delay02'],hashes_source_fixed=hashes),indent=2))
print(json.dumps(checks,indent=2))
