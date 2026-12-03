from pathlib import Path
import json,shutil,tempfile,numpy as np
def show(c,out):
    import omni.ui as ui
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from isaacsim.core.rendering_manager import ViewportManager
    out=Path(out);z=np.load(out/'episode.npz');r=json.loads((out/'report.json').read_text());windows=json.loads((out/'monitor.json').read_text())
    fig,axes=plt.subplots(3,1,figsize=(8,6),layout='constrained',gridspec_kw={'height_ratios':[1,1,.7]})
    t=(np.arange(60)+1)/60
    for j in range(3):
        axes[0].plot(t,z['truth_delta'][:,j]*1000,label='PhysX '+'xyz'[j]);axes[0].plot(t,z['prediction_delta'][:,j]*1000,'--',color=f'C{j}')
    axes[0].set(ylabel='Clamp response [mm]',xlabel='Time [s]');axes[0].legend(ncol=3,fontsize=7)
    time=np.arange(len(windows))/60;rho=np.array([w['rho'] if w['rho'] is not None else np.nan for w in windows]);eligible=np.array([w['status']=='UNVALIDATED' for w in windows])
    axes[1].plot(time,rho,label='raw VARX rho');axes[1].axhline(.9,color='r',ls='--',label='unvalidated candidate threshold')
    axes[1].scatter(time[eligible],rho[eligible],s=4,color='orange',label='excitation gate eligible')
    axes[1].set(ylabel='Spectrum diagnostic',xlabel='Episode time [s]');axes[1].legend(fontsize=7)
    axes[2].imshow(z['masks'].astype(float),aspect='auto',vmin=0,vmax=1,cmap='Blues');axes[2].set(xlabel='28 response channels',ylabel='6 joint masks')
    png=out/'world_model_panel.png';fig.savefig(png,dpi=150);plt.close(fig)
    tmp=Path(tempfile.gettempdir())/'world_model_panel_v1.png';shutil.copy2(png,tmp)
    p=c['follower'].data.root_pos_w.torch[0].numpy()
    ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=tuple(p+np.array([1.0,.9,.4])),target=tuple(p+np.array([.1,0,-.2])))
    panel=ui.Window('Causal world model | integrated SHADOW',width=900,height=940)
    with panel.frame:
        with ui.VStack(spacing=6):
            ui.Label('90-degree mount | E2-compatible fixed-reference regime | no contact')
            ui.Label('Structure surgery + graph-masked FIR + raw rolling spectrum')
            ui.Label('Prediction R2 %.4f | hot pipeline %.1f ms | window p99 %.2f ms'%(r['position']['delta_R2'],r['hot_pipeline_s']*1000,r['raw_monitor']['p99_ms']))
            ui.Label('Health UNVALIDATED | no safety classification | no control action',style={'color':0xff66bbff})
            ui.Label('Insufficient excitation: %.1f%% of windows; integration is not detector validation.'%(r['raw_monitor']['insufficient_fraction']*100),word_wrap=True)
            ui.Label('Solid: paired PhysX response; dashed: frozen masked FIR. Spectrum reads one live stream only.',word_wrap=True)
            ui.Image(str(tmp),height=690)
    c['flight'].world_model_panel=panel
