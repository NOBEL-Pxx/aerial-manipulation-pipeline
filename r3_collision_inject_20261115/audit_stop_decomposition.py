"""Directional stopping excursions and regime-specific empirical tubes."""
import json
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results'/'stop_tube_r29'


def decompose(path, refusal_sample=None):
    path=Path(path); s=json.loads((path/'summary.json').read_text())
    refusal=s['stop']['refusal']; anchor=np.asarray(refusal['position'],float)
    velocity=np.asarray(refusal['velocity'],float)
    flight=np.load(path/'flight.npy')
    if refusal_sample is None:
        events=[json.loads(x) for x in (path/'evidence.jsonl').read_text().splitlines()]
        refusal_sample=int(next(e for e in events if e.get('kind')=='fixed_stop_anchor')['sample'])
    post=flight[int(refusal_sample):]
    d=post-anchor
    h=velocity[:2]; h=h/max(np.linalg.norm(h),1e-12)
    longitudinal=d[:,:2]@h
    lateral=d[:,:2]-longitudinal[:,None]*h[None,:]
    vertical=d[:,2]
    speed=float(np.linalg.norm(velocity))
    return dict(name=path.name,speed_m_s=speed,refusal_sample=int(refusal_sample),
        model_stop_m=.47*speed+speed*speed/5.7,
        samples=len(post),max_3d_m=float(np.linalg.norm(d,axis=1).max()),
        max_forward_m=float(longitudinal.max()),min_forward_m=float(longitudinal.min()),
        max_abs_longitudinal_m=float(np.abs(longitudinal).max()),
        max_lateral_m=float(np.linalg.norm(lateral,axis=1).max()),
        max_abs_vertical_m=float(np.abs(vertical).max()),
        result=s.get('result'),contact_events=(json.loads((path/'contact_probe.json').read_text()).get('contact_events')
            if (path/'contact_probe.json').exists() else None))


def fit(rows,train,test):
    tr=[r for r in rows if r['name'] in train]; te=[r for r in rows if r['name'] in test]
    keys=['max_forward_m','max_lateral_m','max_abs_vertical_m','max_3d_m']
    envelope={k:max(r[k] for r in tr) for k in keys}
    additive=max(r['max_3d_m']-r['model_stop_m'] for r in tr)
    for r in tr+te:
        r['split']='train' if r in tr else 'holdout'
        r['tube_pass']=all(r[k]<=envelope[k]+1e-9 for k in keys)
        r['additive_envelope_m']=r['model_stop_m']+additive
        r['additive_pass']=r['max_3d_m']<=r['additive_envelope_m']+1e-9
    return dict(train=[r['name'] for r in tr],holdout=[r['name'] for r in te],
                axis_envelope_m=envelope,additive_3d_margin_m=additive,
                holdout_axis_pass=all(r['tube_pass'] for r in te),
                holdout_additive_pass=all(r['additive_pass'] for r in te))


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    low=json.loads((ROOT/'results/state_refly_20261121/low_speed_readback.json').read_text())
    names=[r['name'] for r in low['rows'] if r['speed_m_s']<.2]
    wall=[decompose(ROOT/'results/state_refly_20261121'/n) for n in names]
    free=[]
    for n in ['free_low_f600','free_low_f800','free_low_f1000']:
        p=ROOT/'results/r29_20261121'/n
        if not (p/'summary.json').exists(): continue
        ev=[json.loads(x) for x in (p/'evidence.jsonl').read_text().splitlines()]
        a=next(e for e in ev if e.get('kind')=='fixed_stop_anchor')
        free.append(decompose(p,int(a['sample'])))
    wall_fit=fit(wall,[r['name'] for r in wall if r['name'].startswith('g1_')],
                      [r['name'] for r in wall if r['name'].startswith('g2_')])
    free_fit=fit(free,['free_low_f600','free_low_f800'],['free_low_f1000']) if len(free)==3 else None
    result=dict(schema='directional_stop_tube_v1',
        warning='empirical single-seed tubes, not robust reachable sets or universal braking laws',
        wall_contact_sliding=dict(rows=wall,fit=wall_fit),free_space=dict(rows=free,fit=free_fit))
    (OUT/'summary.json').write_text(json.dumps(result,indent=1),encoding='utf-8')
    print(json.dumps(dict(wall_fit=wall_fit,free_fit=free_fit,
                          free_rows=free),indent=1))
if __name__=='__main__': main()
