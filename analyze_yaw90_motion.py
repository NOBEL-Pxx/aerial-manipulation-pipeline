from pathlib import Path
import json,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parent/'results/yaw90_motion_v2'
def metrics(folder):
    s=json.loads((folder/'summary.json').read_text());d=np.load(folder/'arm_motion_trace.npz');a=d['data']
    desired=np.array(s['initial_object'])-.20*np.array(s['approach_direction_world'])
    error=a[:,6:9]-desired
    if 'compensation' in d:compensation=d['compensation']
    else:
        assert s.get('causal_motion_mode','off')=='off'
        compensation=np.zeros((len(a),3))
    demo=np.load(folder/'demonstration.npz')['action']
    candidates=range(1800,min(3000,len(demo)-len(a)))
    start=min(candidates,key=lambda k:np.mean(abs(demo[k+100:k+110,4:9]-a[100:110,1:6])))
    assert abs(demo[start:start+len(a),4:9]-a[:,1:6]).max()<1e-6
    raw=np.load(folder/'data.npz')['data'][start:start+len(a)]
    tilt=float(np.rad2deg(np.linalg.norm(raw[:,19:21],axis=1).max()))
    height=float(abs(raw[:,13]-(raw[:,24]-compensation[:,2])).max()*1000)
    return dict(grasp_pass=s['combined_pass'],tool_rms_mm=float(np.sqrt(np.mean(np.sum(error*error,axis=1)))*1000),
       tool_peak_mm=float(np.linalg.norm(error,axis=1).max()*1000),
       compensation_peak_mm=float(np.linalg.norm(compensation,axis=1).max()*1000),
       active_fraction=float((np.linalg.norm(compensation,axis=1)>1e-12).mean()),
       moving_tilt_max_deg=tilt,moving_height_error_max_mm=height,moving_hover_gate=bool(tilt<=1.2 and height<=5),
       height_tracking_mm=s['lift_hold_height_error_max_mm'],contact_peak_N=s['peak_contact_force_N'])
def main():
    rows=[]
    for seed in [1700,1701,1702]:
        for mode in ['off','causal','shuffled']:
            folder=ROOT/f'demonstrations/seed_{seed}' if mode=='off' else ROOT/f'physical_ab/{mode}_{seed}'
            rows.append(dict(seed=seed,mode=mode,**metrics(folder)))
    summary={mode:dict(mean_tool_rms_mm=float(np.mean([r['tool_rms_mm'] for r in rows if r['mode']==mode])),
        passes=sum(r['grasp_pass'] for r in rows if r['mode']==mode)) for mode in ['off','causal','shuffled']}
    (ROOT/'physical_ab/metrics.json').write_text(json.dumps(dict(rows=rows,means=summary,scope='3 paired cases; bounded analytic feedforward, not neural controller'),indent=2),encoding='utf-8')
    fig,axes=plt.subplots(2,1,figsize=(9,6),layout='constrained')
    for mode in ['off','causal','shuffled']:
        folder=ROOT/'demonstrations/seed_1700' if mode=='off' else ROOT/f'physical_ab/{mode}_1700'
        d=np.load(folder/'arm_motion_trace.npz');s=json.loads((folder/'summary.json').read_text());a=d['data'];desired=np.array(s['initial_object'])-.2*np.array(s['approach_direction_world'])
        axes[0].plot(a[:,0],np.linalg.norm(a[:,6:9]-desired,axis=1)*1000,label=mode)
    a=np.load(ROOT/'demonstrations/seed_1700/arm_motion_trace.npz')['data'];axes[1].plot(a[:,0],a[:,1:6]-a[0,1:6]);axes[1].set(xlabel='Time [s]',ylabel='Arm target change [rad]')
    axes[0].set(ylabel='Tool error, common target [mm]');axes[0].legend()
    for ax in axes:ax.grid(alpha=.2)
    fig.savefig(ROOT/'physical_ab/comparison.png',dpi=160);print(json.dumps(summary))
if __name__=='__main__':main()
