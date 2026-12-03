"""Display frozen held-out residual response results alongside the live stage."""
from pathlib import Path
import json,shutil,tempfile
import numpy as np
def show(c):
    import omni.ui as ui
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    root=Path(__file__).parent/'results/matched_causal_v4'
    r=json.loads((root/'validation.json').read_text());report=r['seeds'][0]
    z=np.load(root/'seed_1806/model_and_predictions.npz');p=z['prediction_delta'];truth=z['truth_delta'];u=z['input_delta'];t=(np.arange(60)+1)/60
    fig,axes=plt.subplots(2,1,figsize=(7,5),layout='constrained')
    for j,color in enumerate(['C0','C1','C2']):
        axes[0].plot(t,(truth[0,:,j]-u[0,:,5+j])*1000,color=color,label='PhysX '+'xyz'[j])
        axes[0].plot(t,(p[0,:,j]-u[0,:,5+j])*1000,'--',color=color,label='Prediction '+'xyz'[j])
        axes[1].plot(t,truth[0,:,6+j]*180/np.pi,color=color)
        axes[1].plot(t,p[0,:,6+j]*180/np.pi,'--',color=color)
    axes[0].set(ylabel='Residual position delta [mm]');axes[0].legend(ncol=3,fontsize=7)
    axes[1].set(ylabel='Attitude delta [deg]',xlabel='Time [s]')
    for ax in axes:ax.grid(alpha=.2)
    png=root/'heldout_residual_response.png';fig.savefig(png,dpi=160);plt.close(fig)
    tmp=Path(tempfile.gettempdir())/'matched_tracking_response.png';shutil.copy2(png,tmp)
    panel=ui.Window('Matched new baseline | causal residual validation',width=760,height=760)
    with panel.frame:
        with ui.VStack(spacing=8):
            ui.Label('90-degree mount | geometry + reference velocity | no contact')
            ui.Label('All seed gates: '+str(r['all_gates_pass']))
            ui.Label('Held-out residual position R2 %.4f | attitude R2 %.4f'%(report['metrics']['residual_position']['delta_R2'],report['metrics']['attitude']['delta_R2']))
            ui.Label('References regenerated after joint-target clamp. Solid: PhysX; dashed: frozen model.',word_wrap=True)
            ui.Label('Offline paired-response validation; model is NOT controlling the UAV.',word_wrap=True)
            ui.Image(str(tmp),height=540)
    c['flight'].matched_validation_window=panel
