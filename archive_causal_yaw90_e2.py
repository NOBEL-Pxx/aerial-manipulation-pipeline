"""Freeze 90-degree E2 data/model provenance and one explicit (G,V,U) operator."""
from pathlib import Path
import ast,hashlib,json,shutil
import numpy as np
import torch
from analyze_causal_yaw90_e2 import response_graph,CHANNELS

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results/causal_yaw90_e2'

def main():
    torch.set_num_threads(2)
    reports=json.loads((OUT/'E2_report.json').read_text())
    assert reports['all_seed_gates_pass']
    calibration=[]
    for seed in [1106,1107,1108]:
        folder=OUT/f'seed_{seed}';schema=json.loads((folder/'schema.json').read_text())
        for name,sha in schema['source_sha256'].items():
            assert hashlib.sha256((OUT/'source'/name).read_bytes()).hexdigest()==sha
        calibration.append(dict(seed=seed,shape=schema['shape'],directory=str(folder.relative_to(OUT))))
    (OUT/'corpus_index.json').write_text(json.dumps(dict(corpora=calibration,total_short_windows=7500,
        train_test_group='seed and configuration; do not randomly split frames'),indent=2),encoding='utf-8')
    model=np.load(OUT/'analysis_1106/calibrated_model.npz')['models']
    schema=json.loads((OUT/'seed_1106/schema.json').read_text());waves=np.load(OUT/'seed_1106/trajectory_clamps.npz')
    config,joint=waves['metadata'][0].astype(int);condition=schema['conditions'][config]
    context=np.r_[1.,condition['target'][:5],condition['height']]
    kernel=(context@model[joint]).reshape(60,28)
    G,start=response_graph(kernel[:,CHANNELS],-waves['command_delta'][0,:,joint])
    I=torch.eye(G.shape[0],dtype=G.dtype);V=I-G;U=torch.linalg.inv(V)
    operator_error=float((U-(I+G+G@G)).abs().max())
    assert operator_error<1e-10
    np.savez(OUT/'analysis_1106/reference_operators.npz',G=G.numpy(),V=V.numpy(),U=U.numpy(),
        output_start=start,output_channels=CHANNELS,context=context)
    engine=Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core\module5_manipulation.py')
    accepted=dict(date='2026-11-06',user_confirmation='看得清，方向和曲线正常',
        installation_yaw_delta_deg=-90,scope='free flight; target-command counterfactuals; 1 second; no contact',
        upstream_module5_sha256=hashlib.sha256(engine.read_bytes()).hexdigest(),
        reference_operator_inverse_vs_two_hop_sum_error=operator_error)
    (OUT/'acceptance.json').write_text(json.dumps(accepted,ensure_ascii=False,indent=2),encoding='utf-8')
    gui=OUT/'gui_source';gui.mkdir(exist_ok=True)
    for name in ['teleop_m1.py','causal_e2_visual.py','analyze_causal_yaw90_e2.py','archive_causal_yaw90_e2.py']:
        shutil.copy2(ROOT/name,gui/name)
    manifest={p.relative_to(OUT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
              for p in OUT.rglob('*') if p.is_file() and p.name!='sha256.json'}
    (OUT/'sha256.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(dict(archived_files=len(manifest),all_seed_gates_pass=True,
                          operator_error=operator_error,user_visual_acceptance=True)))

if __name__=='__main__':main()
