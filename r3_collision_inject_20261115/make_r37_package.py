"""Build the round-37 paper, supplementary archive and checksums."""
from pathlib import Path
import hashlib
import json
import shutil
import zipfile

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
RESULTS = ROOT / 'results'
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
BASE = DELIVERY / 'Physical_AI_supplementary_20261122_r36.zip'
ARCHIVE = DELIVERY / 'Physical_AI_supplementary_20261122_r37.zip'
PDF = PAPER / 'main.pdf'

PAPER_FILES = [
    'main.tex', 'add_identify.tex', 'add_contract.tex', 'app_formal.tex',
    'fig2_three_verdicts.pdf', 'fig5_vehicle.pdf', 'fig7_airframe.jpg',
    'fig4_clearance_timeline.pdf', 'fig8_falsefree.pdf', 'fig9_stop_events.pdf',
    'fig10_braking_cells.pdf', 'fig9_spec_impl.pdf',
    'fig11_gate_decomposition.pdf',
]
NEW_SCRIPTS = [
    'audit_authorization_stop_r37.py', 'audit_flight_r37.py',
    'run_geometry_branch_r37.py', 'audit_geometry_branch_r37.py',
    'audit_geometry_branch_flight_r37.py', 'run_future_fallback_r37.py',
    'audit_future_fallback_r37.py', 'audit_future_fallback_cells_r37.py',
    'make_fig11_r36.py', 'inspect_r37.py', 'make_r37_package.py',
]
ARM_FILES = [
    'config.json', 'contact_probe.json', 'evidence.jsonl', 'exit.json',
    'flight.npy', 'known_free_voxels.json', 'occupied_voxels.json',
    'stderr.log', 'stdout.log', 'summary.json', 'timing.json',
]
FUTURE_FILES = ARM_FILES + ['global_frames.jsonl']

README = '''# Round-37 supplementary evidence

This archive supports an empirical failure analysis, not a demonstrated
real-time runtime-assurance mechanism.

## What changed in r37
Round 36 showed that the reported CLEAR to UNKNOWN change was an evidence-policy
effect, but it left three accounting problems: two differently defined counts
were both called certified, a covered stop window was read as a covered flight,
and a sampled Hausdorff distance was used to refute continuous containment.
Round 37 removes those ambiguities and adds one geometry-only branch.

- Authorization versus stop ledger.  On all 1,049 historical CLEAR queries the
  exact authorization-horizon capsule refuses 532 and the strict predictive
  stop query refuses 164.  The same-query cross table is 516 both clear, 369
  stop-clear but authorization-refused, 1 authorization-clear but stop-refused,
  163 both refused; 532 = 369 + 163 and 164 = 163 + 1.  A passing stop query
  does not certify the permit.
- Full-flight audit.  Both partial arms have 158 uncovered frames, 5.35 percent
  (3x3x3, 2,953 frames) and 5.26 percent (exact, 3,001 frames), in the same
  takeoff interval 536--693, over the first 0.827 m.  The 900/900 stop windows
  do not cover the 24 m that precedes them.
- Geometry-only late-strict branch.  From the same visible trajectory and map,
  strict veto starts at sample 450.  The 3x3x3 block refuses (267/405 unknown),
  stops after 0.720 m with 200/900 covered; exact clears (0/8), flies 24.525 m,
  and stops before the barrier when three occupied cubes enter, with 900/900
  covered.  The block arm is entirely uncovered (145/145 frames); the exact arm
  still has 158 uncovered takeoff frames.  This is a controlled switch, not a
  strict mission from takeoff.
- Executed future state.  Replaying the deterministic exact-partial arm and
  braking at sample 329 reproduces the recorded pose to 0.214 mm.  The stop is
  0.0520 m, rises 1.295 mm, has no contact, and passes the fixed-window physical
  test, but 899 of 900 intervals lack known-free coverage.  The sweep touches
  seven unknown cubes; the 0.4 s lookahead touched five and shared four.  The
  three extra cubes are at z = 7.5 m; the lookahead-only cube is at z = 9.0 m.
  A prediction made from the measured future velocity touches the same seven
  cubes.
- Analytic non-containment.  The executed sweep starts at z = 7.943437 m and
  the lookahead sweep at z = 8.099459 m.  At the same x-y footprint the body
  reaches 7.510437 m while the prediction stops at 7.666459 m, leaving the
  interval [7.510437, 7.666459) inside the execution and outside the prediction.
  This is a closed-form witness, not a sampled Hausdorff inference.  A positive
  sampled-to-sampled distance is explicitly not treated as proof.
- Three predicate names.  Cell-centre distance, 3x3x3 centre block and exact
  closed volume are named separately; "centre" is no longer a predicate name.

## What remains open
The 803 geometry disagreements are reconstructed from map-delta logs, not from
per-query frozen snapshots.  The archive records 7,214 free-label differences
attributable to initialization.  Only one of the 34 visible disagreements has a
fresh executed branch; the remaining 769 are not independently verified here.
The exact geometry has no demonstrated mission-level benefit: its only branch
still ends 24.525 m out and retains 158 uncovered takeoff frames.  Robust
CertifiedStop over all disturbances and a complete perception-decision chain
within 16.67 ms remain unproven.

## Layout
- `paper/`: r37 PDF, source, build log, verification JSON and 28 page renders.
- `code/`: r37 audit, branch, future-state and packaging scripts.
- `results/authorization_stop_r37/`: 1,049-row two-predicate ledger.
- `results/flight_audit_r37/`: full-flight audit of the two partial arms.
- `results/geometry_branch_r37/`: late-strict branch summaries, both raw runs
  and their full-flight audits.
- `results/future_fallback_r37/`: executed future-state fallback, audit and
  cell-set comparison.
- `evidence_summary.json`: values used in the paper.
- `SHA256SUMS_r37.txt`: SHA-256 for every payload entry except the manifest.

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
                'README.md', 'SHA256SUMS_r35.txt', 'SHA256SUMS_r36.txt',
                'r35_verification.json', 'r36_verification.json',
                'evidence_summary.json'}:
            continue
        payload[arc] = old.read(arc)

verify = json.loads((PAPER / '_verify_r37' / 'verification.json').read_text(encoding='utf-8'))
if not verify['all_checks_pass']:
    raise SystemExit('r37 verification is not clean')
ledger = json.loads((RESULTS / 'authorization_stop_r37' / 'ledger.json').read_text(encoding='utf-8'))
flight = json.loads((RESULTS / 'flight_audit_r37' / 'summary.json').read_text(encoding='utf-8'))
gbranch = json.loads((RESULTS / 'geometry_branch_r37' / 'summary.json').read_text(encoding='utf-8'))
gflight = json.loads((RESULTS / 'geometry_branch_r37' / 'flight_summary.json').read_text(encoding='utf-8'))
future = json.loads((RESULTS / 'future_fallback_r37' / 'summary.json').read_text(encoding='utf-8'))
cells = json.loads((RESULTS / 'future_fallback_r37' / 'cell_sets.json').read_text(encoding='utf-8'))

evidence = dict(
    schema='r37_evidence_summary_v1',
    positioning='empirical failure analysis; not a demonstrated real-time runtime-assurance method',
    paper=dict(pages=verify['pages'], bytes=verify['bytes'], words=verify['words'],
               abstract_words=verify['abstract_words'], sha256=verify['sha256'],
               checks=verify['checks'], failed=verify['failed']),
    authorization_stop_ledger=ledger,
    full_flight_audit=flight,
    geometry_only_branch=dict(summary=gbranch, flight=gflight),
    future_state_fallback=dict(summary=future, cell_sets=cells),
    reconciliation=dict(
        authorization_refusals=532, stop_refusals=164,
        both_clear=516, stop_clear_auth_refused=369,
        auth_clear_stop_refused=1, both_refused=163,
        conclusion='the counts are different predicates on different swept objects and time ranges',
    ),
    remaining_limits=dict(
        geometry_disagreements=803,
        independently_frozen_recomputations=0,
        visible_disagreements=34,
        fresh_branch_verified=1,
        unverified=769,
        free_label_differences=7214,
        exact_mission_progress_m=24.524531655009717,
        exact_uncovered_takeoff_frames=158,
        future_stop_uncovered_intervals=899,
        robust_certified_stop='not established',
        complete_chain_latency_ms=168.6,
    ),
)

payload['README.md'] = README.encode('utf-8')
payload['evidence_summary.json'] = json.dumps(evidence, indent=2, ensure_ascii=False).encode('utf-8')
payload['r37_verification.json'] = json.dumps(verify, indent=2).encode('utf-8')
payload['paper/Physical_AI_20261122_r37.pdf'] = PDF.read_bytes()
for name in PAPER_FILES:
    candidates = [PAPER / name, RESULTS / 'r3_campus_switch' / name]
    path = next((p for p in candidates if p.is_file()), None)
    if path is None:
        raise FileNotFoundError(f'missing paper source: {name}')
    payload[f'paper/source/{name}'] = path.read_bytes()
payload['paper/build.log'] = (PAPER / '_build_r37.log').read_bytes()
payload['paper/verification/verification.json'] = (PAPER / '_verify_r37' / 'verification.json').read_bytes()
for png in sorted((PAPER / '_verify_r37').glob('page_*.png')):
    payload[f'paper/verification/{png.name}'] = png.read_bytes()
payload['paper/figures/fig11_gate_decomposition.pdf'] = (PAPER / 'fig11_gate_decomposition.pdf').read_bytes()
payload['paper/figures/fig11_preview.png'] = (PAPER / '_fig11_preview.png').read_bytes()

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
]:
    path = RESULTS / rel
    if not path.is_file():
        raise FileNotFoundError(path)
    payload[f'results/{rel}'] = path.read_bytes()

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
    z.writestr('SHA256SUMS_r37.txt', manifest_text)

digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
(ARCHIVE.with_suffix('.sha256')).write_text(f'{digest}  {ARCHIVE.name}\n', encoding='ascii')

pdf_out = DELIVERY / 'Physical_AI_20261122_r37.pdf'
shutil.copyfile(PDF, pdf_out)
pdf_sha = hashlib.sha256(pdf_out.read_bytes()).hexdigest()
(DELIVERY / 'Physical_AI_20261122_r37.sha256').write_text(
    f'{pdf_sha}  {pdf_out.name}\n', encoding='ascii')

with zipfile.ZipFile(ARCHIVE) as z:
    assert z.testzip() is None
    required = [
        'paper/Physical_AI_20261122_r37.pdf', 'paper/source/main.tex',
        'paper/source/app_formal.tex',
        'paper/source/fig11_gate_decomposition.pdf',
        'paper/verification/verification.json', 'SHA256SUMS_r37.txt',
        'results/authorization_stop_r37/ledger.json',
        'results/flight_audit_r37/summary.json',
        'results/geometry_branch_r37/summary.json',
        'results/geometry_branch_r37/flight_summary.json',
        'results/future_fallback_r37/summary.json',
        'results/future_fallback_r37/cell_sets.json',
    ]
    for arc in required:
        assert arc in z.namelist(), arc
    internal = z.read('paper/Physical_AI_20261122_r37.pdf')
    assert hashlib.sha256(internal).hexdigest() == pdf_sha
    lines = z.read('SHA256SUMS_r37.txt').decode('ascii').strip().splitlines()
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
