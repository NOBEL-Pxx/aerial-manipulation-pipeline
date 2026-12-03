"""English panel: fixed-threshold held-out metrics and fresh physical traces."""
from pathlib import Path
import json,shutil,tempfile,numpy as np

def show(c,out):
    import omni.ui as ui
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from isaacsim.core.rendering_manager import ViewportManager
    from analyze_health_fault import Spectrum,y_value,sustained
    out=Path(out);root=out.parent if (out.parent/'evaluation.json').exists() else Path(__file__).parent/'results/health_labeled_v1'
    evaluation=json.loads((root/'evaluation.json').read_text());thresholds=json.loads((root/'frozen_thresholds.json').read_text())['thresholds']
    model=np.load(root/'healthy_reference.npz');folder=sorted(out.glob('seed_*'))[-1]
    z=np.load(folder/'corpus.npz');schema=json.loads((folder/'schema.json').read_text())
    fig,axes=plt.subplots(3,1,figsize=(8,6),layout='constrained');data={}
    for case,color in [('normal','C0'),('gain060','C3')]:
        pre=z[case+'_pre'];u=z[case+'_input'];post=z[case+'_post'];features=z[case+'_features'];t=np.arange(len(pre))/60
        monitor=Spectrum();rows=np.array([monitor.update(a,b,d) for a,b,d in zip(pre,u,post)])
        X=np.c_[(features-model['mu'])/model['sd'],np.ones(len(pre))]
        error=((X@model['W'])*model['ys']-y_value(z,case))/model['error_sd'];instant=(error*error).mean(1)
        score=np.full(len(pre),np.nan);score[59:]=np.sqrt(np.convolve(instant,np.ones(60)/60,mode='valid'))
        pos_error=np.linalg.norm(post[:,:3]-u[:,5:8],axis=1)*1000
        axes[0].plot(t,pos_error,color=color,label=case);axes[1].plot(t,rows[:,0],color=color);axes[2].plot(t,score,color=color)
        data[case+'_rho']=rows[:,0];data[case+'_innovation']=score
    axes[0].axhline(20,color='gray',ls=':',label='position breach 20mm')
    axes[0].set(ylabel='Tracking error [mm]');axes[0].legend(fontsize=8)
    for ax,name in [(axes[1],'rho'),(axes[2],'innovation')]:
        if thresholds[name] is not None:ax.axhline(thresholds[name],color='k',ls='--',label='frozen healthy threshold')
        ax.set(ylabel=name+' score');ax.legend(fontsize=8)
    for ax in axes:ax.axvline(schema['onset_s'],color='orange',ls='--');ax.grid(alpha=.2)
    axes[2].set(xlabel='Time [s]');png=out/'fault_health_panel.png';fig.savefig(png,dpi=150);plt.close(fig)
    np.savez(out/'fresh_scores.npz',**data)
    tmp=Path(tempfile.gettempdir())/'fault_health_panel_v1.png';shutil.copy2(png,tmp)
    p=c['follower'].data.root_pos_w.torch[0].numpy()
    ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=tuple(p+np.array([1.1,1.,.4])),target=tuple(p+np.array([.1,0,-.2])))
    panel=ui.Window('Labeled actuator fault | '+root.name,width=900,height=950)
    with panel.frame:
        with ui.VStack(spacing=5):
            ui.Label('90-degree mount | fixed A/controller | normal vs motor efficiency 0.60')
            ui.Label('Orange: independent injected fault onset. Thresholds frozen on healthy validation only.',word_wrap=True)
            for name in ['rho','innovation']:
                r=evaluation['detectors'][name]
                ui.Label('%s: test detection %.1f%% | healthy episode false alarm %.1f%% | eligible %.1f%%'%(name,100*r['fault_detection_rate'],100*r['episode_FPR'],100*r['eligible_fraction']))
            ui.Label('Acceptance: '+ ' | '.join(name+(' PASS' if evaluation['detectors'][name]['gate_pass'] else ' FAIL') for name in ['rho','innovation']),style={'color':0xff66bbff})
            ui.Label('Pilot data | wide confidence intervals | diagnostic only / NO control takeover',style={'color':0xff66bbff},word_wrap=True)
            ui.Label('Plots are this fresh physical run; metrics are held-out test seeds. Final view restored to pre-fault hover.',word_wrap=True)
            ui.Image(str(tmp),height=690)
    c['flight'].fault_health_panel=panel
