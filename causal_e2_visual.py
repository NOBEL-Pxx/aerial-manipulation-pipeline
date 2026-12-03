"""Fresh 90-degree GUI counterfactual validation using frozen calibrated weights."""
from pathlib import Path
import json,shutil,tempfile,ast,hashlib
import numpy as np
import torch

def run(c,model_folder,corpus_folder):
    from analyze_causal_yaw90_e2 import core_module,phi_counterfactual,fir_response,score,CHANNELS
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import omni.ui as ui
    model_folder=Path(model_folder);corpus_folder=Path(corpus_folder)
    model_report=json.loads((model_folder/'report.json').read_text())
    contract=json.loads((model_folder.parent/'model_contract.json').read_text())
    schema=json.loads((corpus_folder/'schema.json').read_text())
    assert schema['follower_asset_sha256']==model_report['asset_sha256'],'Installation mismatch'
    assert schema['base_asset_sha256']==model_report['base_asset_sha256'],'Referenced asset mismatch'
    assert schema['hover_controller']=='v3' and schema['thrust_model']=='baseline010'
    import __main__ as main
    node=next(n for n in ast.parse(Path(main.__file__).read_text(encoding='utf-8')).body
              if isinstance(n,ast.ClassDef) and n.name=='FlightController')
    assert hashlib.sha256(ast.dump(node,include_attributes=False).encode()).hexdigest()==contract['controller_ast_sha256']
    for name in ['hover_ctrl_v2.py','teleop_sources.py','teleop_gripper.py']:
        assert schema['source_sha256'][name]==contract['training_source_sha256'][name],name
    models=np.load(model_folder/'predictions.npz')['models']
    waves=np.load(corpus_folder/'trajectory_clamps.npz');meta=waves['metadata'];H=waves['post'].shape[1]
    module=core_module();pred=[];truth=[]
    for i,(config,joint) in enumerate(meta.astype(int)):
        condition=schema['conditions'][config]
        context=np.r_[1.,condition['target'][:5],condition['height']]
        kernel=(context@models[joint]).reshape(H,28)
        factual=waves['factual'][i][:,CHANNELS]
        delta,_=phi_counterfactual(module,factual,waves['factual_pre'][i,0,:21].astype('float64'),kernel[:,CHANNELS],
                                 -waves['command_delta'][i,:,joint])
        pred.append(delta);truth.append((waves['post'][i]-waves['factual'][i])[:,CHANNELS])
    pred=np.stack(pred);truth=np.stack(truth)
    result=dict(seed=schema['seed'],source_model=str(model_folder.resolve()),fresh_configs=len(schema['conditions']),
        position_m=score(pred[:,:,:3],truth[:,:,:3]),attitude_rad=score(pred[:,:,3:6],truth[:,:,3:6]),
        horizon_s=H/60,physical_contact=False,refitted_on_visual_data=False)
    (corpus_folder/'fresh_E2_report.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    np.savez(corpus_folder/'fresh_E2_predictions.npz',prediction_delta=pred,physx_delta=truth)
    fig,axes=plt.subplots(2,1,figsize=(7,5),layout='constrained');times=(np.arange(H)+1)/60
    for ax,offset,scale,title in [(axes[0],0,1000,'Body position intervention response [mm]'),
                                (axes[1],3,180/np.pi,'Body attitude intervention response [deg]')]:
        for j,color in enumerate(['C0','C1','C2']):
            ax.plot(times,truth[1,:,offset+j]*scale,color=color,label='PhysX '+'xyz'[j])
            ax.plot(times,pred[1,:,offset+j]*scale,'--',color=color,label='Prediction '+'xyz'[j])
        ax.set(title=title,xlabel='Time [s]');ax.legend(ncol=3,fontsize=7);ax.grid(alpha=.2)
    png=corpus_folder/'fresh_E2.png';fig.savefig(png,dpi=150);plt.close(fig)
    temporary=Path(tempfile.gettempdir())/'causal_yaw90_e2_validation.png';shutil.copy2(png,temporary)
    panel=ui.Window('CausalPhi E2 | 90-degree mount | fresh validation',width=720,height=760)
    with panel.frame:
        with ui.VStack(spacing=8):
            ui.Label('90-degree installation | frozen model | 1-second counterfactual')
            if model_report.get('shadow_pipeline'):
                ui.Label('Graph-mask FIR shadow | health UNVALIDATED | no control action',word_wrap=True)
            ui.Label('Target commands clamped, actual joints remain dynamic. No contact.',word_wrap=True)
            ui.Label('Position delta R2 %.4f | MAE %.4f mm'%(result['position_m']['delta_R2'],result['position_m']['MAE']*1000))
            ui.Label('Attitude delta R2 %.4f | MAE %.6f rad'%(result['attitude_rad']['delta_R2'],result['attitude_rad']['MAE']))
            ui.Label('Solid: independent PhysX paired replay | dashed: CausalPhi reduced-model prediction',word_wrap=True)
            ui.Image(str(temporary),height=520)
    c['flight'].causal_e2_validation_window=panel
    c['status_label'].text='E2 fresh validation complete | yaw -90 degrees | see CausalPhi E2 panel'
    main.log('E2新位形可视化验证 '+json.dumps(result,ensure_ascii=False))
