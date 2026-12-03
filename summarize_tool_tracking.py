from pathlib import Path
import json,numpy as np
from measure_tool_tracking import measure
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/yaw90_kinematic_v3'
def main():
    rows=[];effects=[]
    for seed in [1700,1701,1702]:
        rows.append(dict(seed=seed,mode='legacy',**measure(ROOT/f'results/yaw90_motion_v2/demonstrations/seed_{seed}')))
        for mode in ['geometry','velocity']:
            rows.append(dict(seed=seed,mode=mode,**measure(OUT/f'{mode}_{seed}')))
        moving=OUT/f'geometry_{seed}';fixed=OUT/f'base_replay_{seed}'
        ma=np.load(moving/'arm_motion_trace.npz');fa=np.load(fixed/'arm_motion_trace.npz')
        assert abs(ma['data'][:,12:15]-fa['data'][:,12:15]).max()<1e-12
        def physical(p,tr):
            s=int(tr['start_row']);return np.load(p/'demonstration.npz')['observation'][s:s+1200,:13]
        x=physical(moving,ma);y=physical(fixed,fa)
        assert abs(x[0]-y[0]).max()<1e-5,'Initial physical root state does not match'
        effect=x[:,:3]-y[:,:3]
        effects.append(dict(seed=seed,root_position_effect_rms_mm=float(np.sqrt(np.mean(np.sum(effect*effect,axis=1)))*1000),
            root_position_effect_peak_mm=float(np.linalg.norm(effect,axis=1).max()*1000),
            moving_tracking_mm=measure(moving)['parts_rms_mm']['translation'],fixed_tracking_mm=measure(fixed)['parts_rms_mm']['translation'],
            scope='net closed-loop effect of arm motion with CoM compensation active, not unregulated reaction force'))
    means={mode:float(np.mean([r['tool_rms_mm'] for r in rows if r['mode']==mode])) for mode in ['legacy','geometry','velocity']}
    final=[r for r in rows if r['mode']=='velocity']
    passed=all(r['tool_rms_mm']<=5 and r['tool_peak_mm']<=10 and r['moving_tilt_deg']<=1.2 and r['moving_height_tracking_mm']<=5 and r['moving_saturation_pct']<1 and r['grasp_pass'] for r in final)
    result=dict(all_three_pass=passed,means=means,rows=rows,same_reference_arm_motion_effect=effects)
    (OUT/'summary.json').write_text(json.dumps(result,indent=2),encoding='utf-8');print(json.dumps(result,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,1,figsize=(10,7),layout='constrained')
    for mode in ['legacy','geometry','velocity']:
        p=ROOT/'results/yaw90_motion_v2/demonstrations/seed_1700' if mode=='legacy' else OUT/f'{mode}_1700'
        a=np.load(p/'arm_motion_trace.npz')['data'];s=json.loads((p/'summary.json').read_text());target=np.array(s['initial_object'])-.2*np.array(s['approach_direction_world'])
        axes[0].plot(a[:,0],np.linalg.norm(a[:,6:9]-target,axis=1)*1000,label=mode)
    axes[0].set(ylabel='Tool error [mm]');axes[0].legend()
    for mode in ['legacy','geometry','velocity']:
        values=[r['tool_rms_mm'] for r in rows if r['mode']==mode];axes[1].plot([1,2,3],values,'o-',label=mode)
    axes[1].set(xlabel='Motion family',ylabel='Tool RMS [mm]',xticks=[1,2,3]);axes[1].legend()
    for ax in axes:ax.grid(alpha=.2)
    fig.savefig(OUT/'tracking_comparison.png',dpi=170)
if __name__=='__main__':main()
