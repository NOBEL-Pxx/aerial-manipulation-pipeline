"""Build the round-38 paper, supplementary archive and checksums."""
from pathlib import Path
import hashlib
import json
import shutil
import zipfile

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
RESULTS = ROOT / 'results'
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
BASE = DELIVERY / 'Physical_AI_supplementary_20261122_r37.zip'
ARCHIVE = DELIVERY / 'Physical_AI_supplementary_20261122_r38.zip'
PDF = PAPER / 'main.pdf'

PAPER_FILES = [
    'main.tex', 'add_identify.tex', 'add_contract.tex', 'app_formal.tex',
    'fig2_three_verdicts.pdf', 'fig4_clearance_timeline.pdf',
    'fig5_vehicle.pdf', 'fig7_airframe.jpg', 'fig8_falsefree.pdf',
    'fig9_stop_events.pdf', 'fig10_braking_cells.pdf', 'fig9_spec_impl.pdf',
    'fig12_evidence_chain.pdf',
]
NEW_SCRIPTS = [
    'audit_permit_interval_r38.py', 'audit_continuous_inclusion_r38.py',
    'audit_certificate_ledger_r38.py', 'audit_certificate_motion_r38.py',
    'freeze_geometry_snapshots_r38.py', 'audit_frozen_geometry_r38.py',
    'audit_future_hausdorff_r38.py',
    'make_fig12_evidence_chain.py', 'inspect_r38.py', 'make_r38_package.py',
]
ARM_FILES = [
    'config.json', 'contact_probe.json', 'evidence.jsonl', 'exit.json',
    'flight.npy', 'known_free_voxels.json', 'occupied_voxels.json',
    'stderr.log', 'stdout.log', 'summary.json', 'timing.json',
]
FUTURE_FILES = ARM_FILES + ['global_frames.jsonl']

README = '''# Round-38 supplementary evidence

This archive supports an empirical failure analysis, not a demonstrated
real-time runtime-assurance mechanism.

## What changed in r38
Round 37 established that the 532 authorization refusals and 164 stop-query
refusals are different predicates, that one geometry-only branch changes
physical execution, and that a 0.4 s lookahead can miss the actual stop. Round
38 does not add a new experiment family. It closes the accounting around those
results and states the audit protocol as the transferable contribution.

- Stop-clear is not horizon containment.  The 1,049-query ledger is 516 both
  clear, 369 stop-clear but horizon-refused, 1 horizon-clear but stop-refused,
  163 both refused.  The paper now calls the 369 cell a non-implication,
  StopQueryClear => / AuthorizationHorizonContained, not 369 deployment errors
  and not PermitValid.  Full PermitValid additionally requires evidence
  freshness and a feasible fallback.
- One executed pre-certificate gap.  At sample 450 the exact stop query checks
  eight cells at t0 + 0.4 s and returns CLEAR with zero unknown and zero
  occupied.  Its certificate starts 24 frames (0.400 s, 0.195 m) later.  In
  frames 450--462, 13 of the 24 preceding frames, the executed capsule
  intersects three unknown cells; the certificate's eight cells and these
  three cells do not intersect.  Of the 120 strict decisions after sample 450,
  119 issue a permit and one rejects.  A per-interval ledger over those 119
  permits controls 2,737 executed frames: 12 frames fail known-free coverage,
  all in the first interval, for 31 unknown cell-frames; only the first issue
  state has body-unknown.  This is a transition-point counterexample, not a
  defect in every query.
- Directed swept-volume error.  The executed stop and the stop predicted from
  the same future state share seven unknown cubes.  A 0.2 mm dense evaluation,
  with a 0.1 mm error bound, gives 3.551 mm actual-to-predicted and 24.439 mm
  predicted-to-actual centreline distance; both are strictly positive, so
  neither continuous tube contains the other.  The shared cube set is not
  continuous containment and changes neither cube count nor contact.
- Frozen-map reproducibility.  Eleven states spanning all five historical
  cases were written as self-contained, hash-verified snapshots and re-run in
  a separate process.  Both predicates reproduce the recorded verdicts and
  cell counts in 11 of 11.  This is a 1.4% stratified sample of the 803,
  not an independent field capture.
- Reusable audit protocol.  Table XVIII names, per check, the input state, the
  checked object, the claimed interval, the map prefix, the verdict, and the
  executed test that can falsify the claim.  It is a six-tuple, not a checklist.

## What remains open
The 803 geometry disagreements are reconstructed from map-delta logs, not from
per-query frozen snapshots; 11 are frozen and reproduced, the other 792 are not
independently verified here, and the archive records 7,214 free-label differences
attributable to initialization. Only one visible disagreement has a fresh
executed branch. The strict gate still makes zero task progress, all 900
fallback intervals remain uncovered, and no CertifiedStop is established. The
exact branch still ends 24.525 m out with 158 uncovered frames. The complete
decision chain remains above the 16.67 ms step, and the evidence comes from one
simulator, one scene and one box.

## Layout
- `paper/`: r38 PDF, source, build log, verification JSON and 28 page renders.
- `code/`: r38 permit-interval, continuous-inclusion, figure, verification and
  packaging scripts, plus the inherited r37 pipeline.
- `results/authorization_stop_r37/`: 1,049-row two-predicate ledger.
- `results/flight_audit_r37/`: full-flight audit of the two partial arms.
- `results/geometry_branch_r37/`: late-strict branch summaries, raw runs and
  full-flight audits.
- `results/future_fallback_r37/`: executed future-state fallback, audit,
  cell-set comparison and directed continuous-inclusion error.
- `results/permit_interval_r38/`: sample-450 certificate interval and the
  24-frame executed prefix.
- `results/certificate_ledger_r38/`: 119 issued permits, control intervals,
  map version, checked cells and executed frame coverage.
- `results/frozen_geometry_r38/`: eleven hash-verified frozen map states,
  their manifest, and the independent two-predicate rerun.
- `results/future_hausdorff_r38/`: dense continuous centreline distances for
  the executed stop against the future-state and lookahead predictions.
- `evidence_summary.json`: values used in the paper.
- `SHA256SUMS_r38.txt`: SHA-256 for every payload entry except the manifest.

## Reproduction boundary
The late-strict arms share the same visible trajectory, map and seed through
sample 426 and change only `WM_EXACT_VOLUME`; strict veto starts at sample 450.
They are not strict from takeoff because a strict gate refuses at sample 306.
The future-state run forces a fixed-anchor brake at sample 329 and is a
deterministic replay, not an online lookahead experiment.  The authorization
and stop predicates charge different swept objects over different time ranges;
neither is a full-mission authorization.
'''

payload = {}
with zipfile.ZipFile(BASE) as old:
    for arc in old.namelist():
        if arc.startswith('paper/') or arc in {
                'README.md', 'SHA256SUMS_r37.txt', 'r37_verification.json',
                'evidence_summary.json'}:
            continue
        payload[arc] = old.read(arc)

verify = json.loads((PAPER / '_verify_r38' / 'verification.json').read_text(encoding='utf-8'))
if not verify['all_checks_pass']:
    raise SystemExit('r38 verification is not clean')
ledger = json.loads((RESULTS / 'authorization_stop_r37' / 'ledger.json').read_text(encoding='utf-8'))
flight = json.loads((RESULTS / 'flight_audit_r37' / 'summary.json').read_text(encoding='utf-8'))
gbranch = json.loads((RESULTS / 'geometry_branch_r37' / 'summary.json').read_text(encoding='utf-8'))
gflight = json.loads((RESULTS / 'geometry_branch_r37' / 'flight_summary.json').read_text(encoding='utf-8'))
future = json.loads((RESULTS / 'future_fallback_r37' / 'summary.json').read_text(encoding='utf-8'))
cells = json.loads((RESULTS / 'future_fallback_r37' / 'cell_sets.json').read_text(encoding='utf-8'))
permit = json.loads((RESULTS / 'permit_interval_r38' / 'summary.json').read_text(encoding='utf-8'))
cont = json.loads((RESULTS / 'future_fallback_r37' / 'continuous_inclusion_r38.json').read_text(encoding='utf-8'))
certled = json.loads((RESULTS / 'certificate_ledger_r38' / 'ledger.json').read_text(encoding='utf-8'))
frozen = json.loads((RESULTS / 'frozen_geometry_r38' / 'audit.json').read_text(encoding='utf-8'))
frozenman = json.loads((RESULTS / 'frozen_geometry_r38' / 'manifest.json').read_text(encoding='utf-8'))
dense = json.loads((RESULTS / 'future_hausdorff_r38' / 'summary.json').read_text(encoding='utf-8'))
qm = json.loads((RESULTS / 'policy_matrix_r36' / 'query_matrix.json').read_text(encoding='utf-8'))

evidence = dict(
    schema='r38_evidence_summary_v1',
    positioning='empirical failure analysis; not a demonstrated real-time runtime-assurance method',
    paper=dict(pages=verify['pages'], bytes=verify['bytes'], words=verify['words'],
               abstract_words=verify['abstract_words'], sha256=verify['sha256'],
               checks=verify['checks'], failed=verify['failed']),
    authorization_stop_ledger=ledger,
    full_flight_audit=flight,
    geometry_only_branch=dict(summary=gbranch, flight=gflight),
    future_state_fallback=dict(summary=future, cell_sets=cells),
    permit_interval=permit,
    certificate_interval_ledger={k: v for k, v in certled.items() if k != 'rows'},
    frozen_geometry=dict(manifest={k: v for k, v in frozenman.items() if k != 'rows'},
                         audit={k: v for k, v in frozen.items() if k != 'rows'}),
    continuous_inclusion=cont,
    dense_future_hausdorff=dense,
    map_states_2x2=qm['matrix'],
    reconciliation=dict(
        authorization_refusals=532, stop_refusals=164,
        both_clear=516, stop_clear_auth_refused=369,
        auth_clear_stop_refused=1, both_refused=163,
        conclusion='StopQueryClear does not imply AuthorizationHorizonContained; the 369 are not deployment errors and not PermitValid',
    ),
    remaining_limits=dict(
        geometry_disagreements=803,
        independently_frozen_recomputations=11,
        visible_disagreements=34,
        fresh_branch_verified=1,
        unverified=792,
        free_label_differences=7214,
        permit_ledger_permits=119,
        permit_ledger_executed_frames=2737,
        permit_ledger_uncovered_frames=12,
        permit_ledger_unknown_cell_frames=31,
        exact_mission_progress_m=24.524531655009717,
        exact_uncovered_takeoff_frames=158,
        pre_certificate_uncovered_frames=13,
        future_stop_uncovered_intervals=899,
        robust_certified_stop='not established',
        complete_chain_latency_ms=168.6,
    ),
)

payload['README.md'] = README.encode('utf-8')
payload['evidence_summary.json'] = json.dumps(evidence, indent=2, ensure_ascii=False).encode('utf-8')
payload['r38_verification.json'] = json.dumps(verify, indent=2).encode('utf-8')
payload['paper/Physical_AI_20261122_r38.pdf'] = PDF.read_bytes()
for name in PAPER_FILES:
    candidates = [PAPER / name, RESULTS / 'r3_campus_switch' / name]
    path = next((p for p in candidates if p.is_file()), None)
    if path is None:
        raise FileNotFoundError(f'missing paper source: {name}')
    payload[f'paper/source/{name}'] = path.read_bytes()
payload['paper/build.log'] = (PAPER / '_build_r38.log').read_bytes()
payload['paper/verification/verification.json'] = (PAPER / '_verify_r38' / 'verification.json').read_bytes()
for png in sorted((PAPER / '_verify_r38').glob('page_*.png')):
    payload[f'paper/verification/{png.name}'] = png.read_bytes()
payload['paper/figures/fig12_evidence_chain.pdf'] = (PAPER / 'fig12_evidence_chain.pdf').read_bytes()
payload['paper/figures/fig12_preview.png'] = (PAPER / '_fig12_preview.png').read_bytes()

for name in NEW_SCRIPTS:
    payload[f'code/{name}'] = (PAPER / name).read_bytes()
payload['code/live_index.py'] = (ROOT / 'live_index.py').read_bytes()
payload['code/exact_geometry.py'] = (ROOT / 'exact_geometry.py').read_bytes()

for rel in [
    'authorization_stop_r37/ledger.json',
    'flight_audit_r37/summary.json',
    'geometry_branch_r37/summary.json',
    'geometry_branch_r37/flight_summary.json',
    'future_fallback_r37/summary.json',
    'future_fallback_r37/cell_sets.json',
    'future_fallback_r37/continuous_inclusion_r38.json',
    'permit_interval_r38/summary.json',
    'certificate_ledger_r38/ledger.json',
    'frozen_geometry_r38/manifest.json',
    'frozen_geometry_r38/audit.json',
    'future_hausdorff_r38/summary.json',
]:
    path = RESULTS / rel
    if not path.is_file():
        raise FileNotFoundError(path)
    payload[f'results/{rel}'] = path.read_bytes()

for snap in sorted((RESULTS / 'frozen_geometry_r38').glob('*__seq*.json')):
    payload[f'results/frozen_geometry_r38/{snap.name}'] = snap.read_bytes()

for arm_key, arm_dir in [
    ('centre', 'geometry_branch_r37/centre/visible_centre_late_strict_r37'),
    ('exact', 'geometry_branch_r37/exact/visible_exact_late_strict_r37'),
]:
    for name in ARM_FILES:
        path = RESULTS / arm_dir / name
        if not path.is_file():
            raise FileNotFoundError(path)
        payload[f'results/{arm_dir}/{name}'] = path.read_bytes()

future_dir = 'future_fallback_r37/visible_future_fallback_w15'
for name in FUTURE_FILES:
    path = RESULTS / future_dir / name
    if not path.is_file():
        raise FileNotFoundError(path)
    payload[f'results/{future_dir}/{name}'] = path.read_bytes()
payload['results/future_fallback_r37/PREREG.json'] = (RESULTS / 'future_fallback_r37' / 'PREREG.json').read_bytes()

manifest = [f'{hashlib.sha256(data).hexdigest()}  {arc}' for arc, data in payload.items()]
manifest_text = '\n'.join(sorted(manifest, key=lambda x: x.split('  ', 1)[1])) + '\n'

DELIVERY.mkdir(parents=True, exist_ok=True)
with zipfile.ZipFile(ARCHIVE, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
    for arc in sorted(payload):
        z.writestr(arc, payload[arc])
    z.writestr('SHA256SUMS_r38.txt', manifest_text)

digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
(ARCHIVE.with_suffix('.sha256')).write_text(f'{digest}  {ARCHIVE.name}\n', encoding='ascii')

pdf_out = DELIVERY / 'Physical_AI_20261122_r38.pdf'
shutil.copyfile(PDF, pdf_out)
pdf_sha = hashlib.sha256(pdf_out.read_bytes()).hexdigest()
(DELIVERY / 'Physical_AI_20261122_r38.sha256').write_text(
    f'{pdf_sha}  {pdf_out.name}\n', encoding='ascii')

with zipfile.ZipFile(ARCHIVE) as z:
    assert z.testzip() is None
    required = [
        'paper/Physical_AI_20261122_r38.pdf', 'paper/source/main.tex',
        'paper/source/app_formal.tex',
        'paper/source/fig12_evidence_chain.pdf',
        'paper/verification/verification.json', 'SHA256SUMS_r38.txt',
        'results/authorization_stop_r37/ledger.json',
        'results/flight_audit_r37/summary.json',
        'results/geometry_branch_r37/summary.json',
        'results/geometry_branch_r37/flight_summary.json',
        'results/future_fallback_r37/summary.json',
        'results/future_fallback_r37/cell_sets.json',
        'results/future_fallback_r37/continuous_inclusion_r38.json',
        'results/permit_interval_r38/summary.json',
        'results/certificate_ledger_r38/ledger.json',
        'results/frozen_geometry_r38/manifest.json',
        'results/frozen_geometry_r38/audit.json',
        'results/future_hausdorff_r38/summary.json',
        'code/audit_permit_interval_r38.py',
        'code/audit_continuous_inclusion_r38.py',
        'code/audit_certificate_ledger_r38.py',
        'code/freeze_geometry_snapshots_r38.py',
        'code/audit_frozen_geometry_r38.py',
        'code/audit_future_hausdorff_r38.py',
    ]
    for arc in required:
        assert arc in z.namelist(), arc
    internal = z.read('paper/Physical_AI_20261122_r38.pdf')
    assert hashlib.sha256(internal).hexdigest() == pdf_sha
    lines = z.read('SHA256SUMS_r38.txt').decode('ascii').strip().splitlines()
    bad = []
    for line in lines:
        sha, arc = line.split('  ', 1)
        if hashlib.sha256(z.read(arc)).hexdigest() != sha:
            bad.append(arc)
    files = len(z.namelist())

print(json.dumps({'pdf': str(pdf_out), 'pdf_sha256': pdf_sha,
                  'pdf_pages': verify['pages'], 'pdf_bytes': pdf_out.stat().st_size,
                  'archive': str(ARCHIVE), 'archive_sha256': digest,
                  'archive_files': files, 'archive_bytes': ARCHIVE.stat().st_size,
                  'manifest_entries': len(lines), 'manifest_mismatches': bad},
                 indent=2))
