"""Healthy-only amplitude selection; never inspect fault/test outcomes."""
from pathlib import Path
import subprocess,sys,json,numpy as np
from analyze_health_fault import Spectrum,sustained
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/health_excitation_pilot'
if __name__=='__main__':
    OUT.mkdir(exist_ok=True)
    (OUT/'protocol.json').write_text(json.dumps(dict(seed=2706,scales=[.1,.03,.01],healthy_only=True,
        selection='first largest scale with >=80% spectral excitation eligibility and zero sustained preregistered physical breaches; no fault information; do not retune performance bounds'),indent=2))
    rows=[]
    for scale in [.1,.03,.01]:
        p=OUT/f'scale_{scale:.2f}';p.mkdir(exist_ok=True)
        cmd=[sys.executable,'-u','-X','utf8','teleop_m1.py','--headless','--health-corpus','--health-healthy-only','--health-seeds','2706',
            '--health-excitation-scale',str(scale),'--physical-grasp','--causal-calibration-only','--tool-tracking','geometry_velocity',
            '--causal-output',str(p),'--follower-asset','assets/mounted_arl_so101_down_yaw_m90_candidate.usda','--hold','0']
        with (p/'console.log').open('w',encoding='utf8') as log:result=subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=300)
        if result.returncode:raise RuntimeError('Pilot failed')
        z=np.load(p/'seed_2706/corpus.npz');pre=z['normal_pre'];u=z['normal_input'];post=z['normal_post'];monitor=Spectrum()
        windows=np.array([monitor.update(a,b,c) for a,b,c in zip(pre,u,post)])
        pos=np.linalg.norm(post[:,:3]-u[:,5:8],axis=1);tilt=np.linalg.norm(post[:,6:8],axis=1);rate=np.linalg.norm(post[:,9:12],axis=1)
        breach=sustained((pos>.02)|(tilt>.08)|(rate>.3),12)
        row=dict(scale=scale,coverage=float(windows[59:,1].mean()),performance_breach=bool(breach.any()),max_position_mm=float(pos.max()*1000),max_tilt_rad=float(tilt.max()),max_body_rate=float(rate.max()))
        rows.append(row);print(json.dumps(row),flush=True)
        if row['coverage']>=.8 and not row['performance_breach']:break
    selected=next((r['scale'] for r in rows if r['coverage']>=.8 and not r['performance_breach']),None)
    (OUT/'selection.json').write_text(json.dumps(dict(selected_scale=selected,healthy_results=rows),indent=2))
