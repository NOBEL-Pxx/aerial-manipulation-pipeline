from pathlib import Path
import json,shutil,hashlib,re
ROOT=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    v1=ROOT/'results/health_labeled_v1';v2=ROOT/'results/health_labeled_v2'
    protocol=json.loads((v2/'protocol.json').read_text());evaluation=json.loads((v2/'evaluation.json').read_text())
    assert json.loads((v2/'integrity.json').read_text())['all_pass']
    sources=['teleop_m1.py','health_fault_collect.py','run_health_fault_v2.py','analyze_health_fault.py','health_fault_view.py','audit_health_corpus.py','pilot_health_excitation.py','archive_health_validation.py']
    dest=v2/'source';dest.mkdir(exist_ok=True)
    for name in sources:shutil.copy2(ROOT/name,dest/name)
    masses=[]
    for split,seeds in protocol['splits'].items():
        text=(v2/split/'console.log').read_text(encoding='utf8')
        masses.extend(map(float,re.findall(r'总质量实测=([0-9.]+)kg',text)))
        for seed in seeds:
            schema=json.loads((v2/split/f'seed_{seed}/schema.json').read_text())
            for name,expected in schema['source_sha256'].items():assert sha(ROOT/name)==expected,(name,'source mismatch')
    assert len(masses)==3 and len(set(masses))==1
    dependencies=[ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda',Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\assets\mounted_arl_so101_down.usd')]
    core=Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core');dependencies+=list(core.glob('module*.py'))
    hashes={str(p):sha(p) for p in dependencies}
    old=json.loads((ROOT/'results/separated_causal_v5/seed_1906/identification.json').read_text())['native_operator']['upstream_sha256']
    assert hashes[str(core/'module5_manipulation.py')]==old
    (v2/'dependencies.json').write_text(json.dumps(dict(hashes=hashes,measured_startup_masses_kg=masses,
        view_source_note='GUI image was produced before the cosmetic window-title suffix update; stored source is final version; numeric evaluator and collector hashes verified'),indent=2))
    (v2/'acceptance.json').write_text(json.dumps(dict(confirmation='看得清，方向和结果面板正常',
        scope='90-degree installation, independent fault curves, FAIL/no takeover state',data_integrity_pass=True,
        detector_gate_pass={k:v['gate_pass'] for k,v in evaluation['detectors'].items()},default_deployment=False),ensure_ascii=False,indent=2),encoding='utf8')
    # Historical source, not current source, must match the first corpus.
    for split in ['train','validation','test']:
        for p in (v1/split).glob('seed_*'):
            schema=json.loads((p/'schema.json').read_text())
            for name,expected in schema['source_sha256'].items():
                historical=v1/'source'/name
                if historical.exists():assert sha(historical)==expected,(name,'historical mismatch')
    for folder in [v1,v2,ROOT/'results/health_excitation_pilot']:
        h={str(p.relative_to(folder)):sha(p) for p in folder.rglob('*') if p.is_file() and p.name!='sha256.json' and p.suffix!='.log'}
        (folder/'sha256.json').write_text(json.dumps(h,indent=2))
        print(folder.name,'archived',len(h),'artifacts')
if __name__=='__main__':main()
