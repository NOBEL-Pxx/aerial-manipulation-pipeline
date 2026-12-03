"""Independent round-29 readback: timing, mission utility and map equivalence."""
import json
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results'/'r29_20261121'
VALID=['strict_bootstrap_safe_scan','visible_occupied_safe_scan','visible_occupied_safe_scan_long',
       'visible_occupied_safe_scan_legacy','free_low_f600','free_low_f800','free_low_f1000']


def stats(x):
    if not x: return dict(n=0)
    a=np.asarray(x,float)
    return dict(n=len(a),p50=float(np.percentile(a,50)),p95=float(np.percentile(a,95)),
                p99=float(np.percentile(a,99)),max=float(a.max()),mean=float(a.mean()))


def series(t,key,value=None):
    rows=t.get(key,[])
    if value is not None:
        return [e[value] for e in rows if isinstance(e,dict) and value in e]
    return [e if isinstance(e,(int,float)) else e for e in rows if e is not None]


def timing_summary(p):
    f=p/'timing.json'
    if not f.exists(): return {}
    t=json.loads(f.read_text())
    series_map={
        'index_update_ms':series(t,'index_series'),
        'gate_block_ms':series(t,'gate_series'),
        'stop_query_ms':series(t,'query_series'),
        'combined_decision_ms':series(t,'gate_series','combined_decision_ms'),
        'map_update_ms':series(t,'sense_stages','map_ms'),
        'perception_total_ms':series(t,'sense_stages','total_ms'),
    }
    for k in ['decision_to_hold_command_ms','decision_to_actuator_write_ms',
              'decision_to_physics_return_ms','decision_to_simulation_return_ms']:
        series_map[k]=series(t,'scan_timeline',k)
    out={k:stats(v) for k,v in series_map.items() if v}
    for k,v in series_map.items():
        if v and (k.startswith('decision_to_') or k=='gate_block_ms'):
            out[k]['over_16_67_ms']=sum(x>16.67 for x in v)
    return out


def scan(name):
    p=OUT/name
    if not (p/'summary.json').exists(): return dict(name=name,complete=False)
    s=json.loads((p/'summary.json').read_text()); f=np.load(p/'flight.npy')
    ev=[json.loads(x) for x in (p/'evidence.jsonl').read_text().splitlines()] if (p/'evidence.jsonl').exists() else []
    anchor=next((e for e in ev if e.get('kind')=='fixed_stop_anchor'),None)
    contact=json.loads((p/'contact_probe.json').read_text()) if (p/'contact_probe.json').exists() else {}
    row=dict(name=name,complete=True,result=s.get('result'),halted=s.get('halted'),
        samples=len(f),horizontal_progress_m=float(np.linalg.norm(f[:,:2]-f[0,:2],axis=1).max()),
        path_length_m=float(np.linalg.norm(np.diff(f,axis=0),axis=1).sum()) if len(f)>1 else 0.,
        obstacle_min_center_clearance_m=s.get('obstacle_min_center_clearance_m'),
        contact_events=contact.get('contact_events'),contact_frames=contact.get('unique_contact_poll_frames'),
        refusal_sample=None if anchor is None else anchor['sample'],
        refusal_velocity=None if anchor is None else anchor['velocity'],
        stop=s.get('stop'),timing_summary=timing_summary(p),events=ev)
    return row


def equivalence(a,b):
    if not a or not b or not a.get('complete') or not b.get('complete'): return None
    pa=OUT/a['name']; pb=OUT/b['name']
    fa=np.load(pa/'flight.npy'); fb=np.load(pb/'flight.npy')
    n=min(len(fa),len(fb))
    def verdicts(rows,kind):
        return [(e.get('sample'),e.get('verdict'),e.get('first_offence_m'))
                for e in rows['events'] if e.get('kind')==kind]
    def cells(p,key):
        return {tuple(x) for x in json.loads((p/key).read_text())}
    fa_cells=cells(pa,'known_free_voxels.json'); fb_cells=cells(pb,'known_free_voxels.json')
    oa=cells(pa,'occupied_voxels.json'); ob=cells(pb,'occupied_voxels.json')
    return dict(common_frames=n,length_delta=abs(len(fa)-len(fb)),
        max_position_difference_m=float(np.linalg.norm(fa[:n]-fb[:n],axis=1).max()) if n else None,
        free_symmetric_difference=len(fa_cells^fb_cells),occupied_symmetric_difference=len(oa^ob),
        prospective_verdict_differences=sum(x!=y for x,y in zip(verdicts(a,'prospective_check'),verdicts(b,'prospective_check'))),
        prospective_counts=[len(verdicts(a,'prospective_check')),len(verdicts(b,'prospective_check'))],
        guarded_verdict_differences=sum(x!=y for x,y in zip(verdicts(a,'guarded_query'),verdicts(b,'guarded_query'))),
        guarded_counts=[len(verdicts(a,'guarded_query')),len(verdicts(b,'guarded_query'))])


def main():
    rows={n:scan(n) for n in VALID}
    # Keep the large evidence journals out of the aggregate readback.
    compact={n:{k:v for k,v in r.items() if k!='events'} for n,r in rows.items()}
    result=dict(schema='r29_readback_v1',runs=compact,
        vectorized_vs_legacy=equivalence(rows.get('visible_occupied_safe_scan'),
                                         rows.get('visible_occupied_safe_scan_legacy')),
        excluded_pilots=sorted(p.name for p in OUT.iterdir() if p.is_dir() and
            any(tag in p.name for tag in ('invalid','premature','pilot','prospective_off_truthy','600_timeout','map_gate_still_enabled','trigger_inside_disabled_gate','speed_confound'))))
    (OUT/'readback.json').write_text(json.dumps(result,indent=1),encoding='utf-8')
    print(json.dumps(result,indent=1))
if __name__=='__main__': main()
