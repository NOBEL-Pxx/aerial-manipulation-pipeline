"""Archive exact run sources and model/data hashes without replacing results."""
from pathlib import Path
import hashlib,json,shutil,sys
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/separated_causal_v5'
def archive_collection():
    dest=OUT/'collection_source';dest.mkdir(exist_ok=True)
    schemas=[json.loads((OUT/f'seed_{seed}/schema.json').read_text()) for seed in [1906,1907,1908]]
    for name in schemas[0]['source_sha256']:
        source=ROOT/name;sha=hashlib.sha256(source.read_bytes()).hexdigest()
        assert all(schema['source_sha256'][name]==sha for schema in schemas),(name,'source mismatch')
        shutil.copy2(source,dest/name)
    for name in ['run_separated_tracking.py','analyze_separated_tracking.py']:
        shutil.copy2(ROOT/name,dest/name)
    print('Collection source hashes verified across all three seeds')
def finish():
    dest=OUT/'evaluation_source';dest.mkdir(exist_ok=True)
    for name in ['teleop_m1.py','separated_tracking_collect.py','analyze_separated_tracking.py','train_separated_corrector.py','run_separated_policy_test.py','analyze_separated_policy.py','separated_tracking_view.py','action_tool_metrology.py']:
        shutil.copy2(ROOT/name,dest/name)
    dependencies={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda',ROOT/'results/yaw90_kinematic_v3/fk_model.npz']}
    (OUT/'dependencies.json').write_text(json.dumps(dependencies,indent=2))
    hashes={str(p.relative_to(OUT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in OUT.rglob('*') if p.is_file() and p.name!='sha256.json' and p.suffix!='.log'}
    (OUT/'sha256.json').write_text(json.dumps(hashes,indent=2))
    print('Archived',len(hashes),'artifacts')
if __name__=='__main__':archive_collection() if sys.argv[1]=='collection' else finish()
