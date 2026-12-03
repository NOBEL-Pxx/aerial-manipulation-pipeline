"""English result panel with a live new-seed no-contact corrected rollout."""
from pathlib import Path
import json,shutil,tempfile
import numpy as np

def show(c):
    import omni.ui as ui
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from isaacsim.core.rendering_manager import ViewportManager
    root=Path(__file__).parent/'results/separated_causal_v5'
    report=json.loads((root/'identification.json').read_text());policy=json.loads((root/'policy_results.json').read_text())
    model=np.load(root/'seed_1906/identified_model.npz');curves=np.load(root/'policy_curves.npz');t=(np.arange(60)+1)/60
    fig,axes=plt.subplots(2,1,figsize=(7.2,5),layout='constrained')
    for j,(name,color) in enumerate(zip(['Joint only','Reference only','Both'],['C0','C1','C2'])):
        axes[0].plot(t,model['truth'][0,1,j,:,0]*1000,color=color,label=name+' PhysX')
        axes[0].plot(t,model['prediction'][0,1,j,:,0]*1000,'--',color=color)
    axes[0].set(ylabel='Held-out body delta X [mm]');axes[0].legend(fontsize=8)
    for v in ['baseline','ordinary','causal','shuffled','reference_only']:
        axes[1].plot(t,np.linalg.norm(curves[v],axis=-1).mean(0)*1000,label=v)
    axes[1].set(ylabel='Fresh PhysX tracking error [mm]',xlabel='Time [s]');axes[1].legend(ncol=4,fontsize=8)
    for ax in axes:ax.grid(alpha=.2)
    png=root/'separated_paths_and_action_test.png';fig.savefig(png,dpi=160);plt.close(fig)
    tmp=Path(tempfile.gettempdir())/'separated_action_validation.png';shutil.copy2(png,tmp)
    p=c['follower'].data.root_pos_w.torch[0].numpy()
    ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=tuple(p+np.array([1.1,1.,.35])),target=tuple(p+np.array([.15,0.,-.20])))
    panel=ui.Window('Independent interventions | one-step action corrector',width=820,height=810)
    with panel.frame:
        with ui.VStack(spacing=8):
            ui.Label('90-degree mount | no contact | original controller unchanged')
            ui.Label('Independent pathway prediction gates: '+str(report['all_gates_pass']))
            ui.Label('Frozen MLP training completed; bounded reference action: +/- 3 mm')
            ui.Label('Fresh PhysX mean RMS: baseline %.3f / ordinary %.3f / causal %.3f mm'%tuple(policy['summary'][v]['rms_mm'] for v in ['baseline','ordinary','causal']))
            ui.Label('Identified prior vs ordinary root improvement: '+str(policy['identified_prior_vs_ordinary_supported']))
            ui.Label('Extra arm-path benefit supported: '+str(policy['arm_path_increment_supported'])+' | no CausalPhi-only performance claim')
            ui.Label('Top: held-out path responses. Bottom: 18 fresh configuration action tests. This window is a separate new-seed demonstration.',word_wrap=True)
            ui.Image(str(tmp),height=540)
    c['flight'].separated_window=panel
