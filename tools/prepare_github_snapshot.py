"""Build an explicit, size-limited collaboration import list; never stages files.

No credentials are read by this script. Suspect secret values are never printed.
Run again after deciding scope; inspect tools/github_snapshot_manifest.json.
"""
import gzip,hashlib,json,re
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
ALLOW={'.py','.md','.sh','.ps1','.launch','.yaml','.yml','.xml','.json','.toml','.ini','.cfg','.cpp','.h','.hpp','.c','.cmake','.urdf','.xacro','.tex','.bib','.patch'}
DENY_PARTS={'.git','__pycache__','node_modules','.venv','build','devel','install',
            '3rd_party','third_party','upstream','external','c_generated_code','westlake-campus-game'}
PATTERNS=[
    re.compile(rb'-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----'),
    re.compile(rb'(?:gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{30,})'),
    re.compile(rb'\b(?:sk-(?:proj-)?[A-Za-z0-9_-]{24,}|hf_[A-Za-z0-9]{25,}|AKIA[A-Z0-9]{16})\b'),
    re.compile(rb'''(?i)(?:api[_-]?key|password|access[_-]?token|secret[_-]?key)\s*[:=]\s*['"]([A-Za-z0-9_+/=.-]{24,})['"]'''),
]
files={};blocked=[];oversized=[];nested_repos=set()
def add(p,limit=2_000_000):
    if not p.is_file() or any(x in DENY_PARTS or x.startswith('_package') for x in p.relative_to(ROOT).parts):return
    if '.bak' in p.name or p.name.startswith('.env'):return
    for parent in p.parents:
        if parent==ROOT:break
        if (parent/'.git').exists():
            nested_repos.add(parent.relative_to(ROOT).as_posix());return
    if p.stat().st_size>limit:oversized.append(str(p.relative_to(ROOT)).replace('\\','/'));return
    data=p.read_bytes()
    if any(pattern.search(data) for pattern in PATTERNS):
        blocked.append(str(p.relative_to(ROOT)).replace('\\','/'));return
    key=p.relative_to(ROOT).as_posix()
    files[key]=dict(bytes=len(data),sha256=hashlib.sha256(data).hexdigest())
for p in ROOT.iterdir():
    if p.is_file() and not p.name.startswith('_') and (p.suffix in {'.py','.md','.sh','.ps1'} or p.name in {'.gitignore','.gitattributes'}):add(p)
for folder in ['tools','research','r3_collision_inject_20261115','FixedRotorArm','workbench_build','baselines']:
    for p in (ROOT/folder).rglob('*'):
        if (p.suffix.lower() in ALLOW or p.name in {'CMakeLists.txt','LICENSE','COPYING','NOTICE'}) and p.name not in {'github_snapshot_manifest.json','github_publish_paths.txt'}:add(p)
for p in (ROOT/'assets').glob('*'):
    if p.name=='README_COLLAB.md' or p.suffix=='.usda':add(p)
for p in (ROOT/'results/braking_boundary_20261120/source').glob('*.py'):add(p)
add(ROOT/'results/stop_predictor_v1_20261121/model.json')
prefixes=['ego_isaac_','ego_swarm_smoke_20261203','ego_campus_preflight_20261203','pose_collision_challenge_20261203','pose_bound_validation_20261122']
small_json={'result.json','route_audit.json','protocol.json','provenance.json','metrics.json','score.json','comparison.json',
    'PREREG.json','SOURCE_AMENDMENT.json','INPUT_PROVENANCE.json','events.json','contact_probe.json','contact_diagnostics.json',
    'pose_prediction_before_brake.json','site_candidates.json','selected_site.json'}
for folder in (ROOT/'results').iterdir():
    if not folder.is_dir() or not any(folder.name.startswith(s) for s in prefixes):continue
    for p in folder.rglob('*'):
        if p.suffix=='.md' or p.name in small_json or ('source' in p.parts and p.suffix=='.py'):add(p)
        elif p.name in {'route_audit.png','inspection_rgb.png','initial_rgb_debug.png'}:add(p)
    if folder.name=='ego_swarm_smoke_20261203':add(folder/'summary.json',1_500_000)
# Full evidence for the latest accepted campus run; keep raw bytes in gzip.
artifact_root=ROOT/'artifacts';artifact_root.mkdir(exist_ok=True)
evidence=[]
for relative in ['results/ego_isaac_campus_20261203_b/trace.jsonl',
                 'results/ego_isaac_campus_20261203_b/body_pose_frames.jsonl',
                 'results/ego_isaac_campus_20261203_b/contact_pairs.jsonl',
                 'results/ego_isaac_campus_20261203_b/sensor_frames.jsonl',
                 'results/ego_isaac_campus_20261203_b/initial_rgbd.npz',
                 'results/ego_isaac_roundtrip_20261203_c/trace.jsonl']:
    p=ROOT/relative
    if not p.exists():continue
    data=p.read_bytes()
    if any(pattern.search(data) for pattern in PATTERNS):blocked.append(relative);continue
    compressed=relative.replace('/','__')+'.gz'
    dest=artifact_root/compressed
    if not dest.exists():
        with dest.open('wb') as f:
            with gzip.GzipFile(filename='',fileobj=f,mode='wb',mtime=0,compresslevel=9) as z:z.write(data)
    assert gzip.decompress(dest.read_bytes())==data
    evidence.append(dict(source=relative,archive=dest.relative_to(ROOT).as_posix(),
        raw_bytes=len(data),raw_sha256=hashlib.sha256(data).hexdigest(),
        archive_bytes=dest.stat().st_size,archive_sha256=hashlib.sha256(dest.read_bytes()).hexdigest()))
    files[dest.relative_to(ROOT).as_posix()]=dict(bytes=dest.stat().st_size,sha256=hashlib.sha256(dest.read_bytes()).hexdigest())
(artifact_root/'manifest.json').write_text(json.dumps(dict(schema='collaboration_evidence_v1',files=evidence),indent=2),encoding='utf-8')
add(artifact_root/'manifest.json')
manifest=dict(schema='github_collaboration_import_v1',files=files,
    excluded_suspected_secrets=sorted(set(blocked)),excluded_oversized=sorted(set(oversized)),
    excluded_nested_repositories=sorted(nested_repos),
    note='Manifest does not include itself; paths are explicitly selected, never git add .')
(ROOT/'tools/github_snapshot_manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False),encoding='utf-8')
paths=sorted(files)+['tools/github_snapshot_manifest.json']
(ROOT/'tools/github_publish_paths.txt').write_text(''.join(p+'\n' for p in paths),encoding='utf-8')
print(json.dumps(dict(selected_files=len(paths),total_bytes=sum(v['bytes'] for v in files.values()),
    suspected_secret_files=len(set(blocked)),oversized_files=len(set(oversized)),compressed_evidence_files=len(evidence)),indent=2))
