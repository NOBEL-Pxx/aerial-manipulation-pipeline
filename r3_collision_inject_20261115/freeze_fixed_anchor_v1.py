"""Freeze the accepted implementation and evidence before boundary testing."""
import hashlib,json,shutil
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'baselines/fixed_anchor_v1_20261120'
OUT.mkdir(parents=True,exist_ok=False)
(OUT/'source').mkdir();(OUT/'evidence').mkdir()
names=['teleop_m1.py','campus_inspection.py','collision_probe.py','guarded_inspection.py',
       'guarded_inspection_v2.py','guarded_inspection_select.py','teleop_sources.py',
       'teleop_gripper.py','leader_handle.py','manual_flight.py','thrust_models.py']
hashes={}
for name in names:
    shutil.copy2(ROOT/name,OUT/'source'/name)
    hashes[name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
evidence=ROOT/'results/fixed_anchor_audit_20261120'
for name in ['PREREG.json','REPORT.md','score.json','paired_state_checks.json','source_amendment.json','fixed_anchor_comparison.png']:
    shutil.copy2(evidence/name,OUT/'evidence'/name)
raw_hashes={str(p.relative_to(evidence)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in evidence.rglob('*') if p.is_file() and 'visual_fixed_delay02' not in p.parts}
asset=ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'
manifest=dict(version='fixed_anchor_v1',dt=1/60,source_hashes=hashes,
    asset=str(asset),asset_sha256=hashlib.sha256(asset.read_bytes()).hexdigest(),
    raw_evidence_root=str(evidence),raw_evidence_hashes=raw_hashes,
    acceptance='user visually confirmed stopped, no collision; finite 5-second sensor window',
    limitations=['single scene and seed','oracle assistance','no continuous swept-body certificate'])
(OUT/'MANIFEST.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
print(OUT)
