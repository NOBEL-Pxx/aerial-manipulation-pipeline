"""Build the round-36 paper, supplementary archive and checksums."""
from pathlib import Path
import hashlib
import json
import shutil
import zipfile

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
RESULTS = ROOT / 'results'
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
BASE = DELIVERY / 'Physical_AI_supplementary_20261121_r35.zip'
ARCHIVE = DELIVERY / 'Physical_AI_supplementary_20261122_r36.zip'
PDF = PAPER / 'main.pdf'

PAPER_FILES = [
    'main.tex', 'add_identify.tex', 'add_contract.tex', 'app_formal.tex',
    'fig2_three_verdicts.pdf', 'fig5_vehicle.pdf', 'fig7_airframe.jpg',
    'fig4_clearance_timeline.pdf', 'fig8_falsefree.pdf', 'fig9_stop_events.pdf',
    'fig10_braking_cells.pdf', 'fig9_spec_impl.pdf',
    'fig11_gate_decomposition.pdf',
]
NEW_SCRIPTS = [
    'query_matrix_r36.py', 'query_population_r36.py', 'run_policy_arm_r36.py',
    'branch_acceptance_r36.py', 'audit_temporal_alignment_r36.py',
    'audit_containment_r36.py', 'make_fig11_r36.py', 'inspect_r36.py',
    'make_r36_package.py',
]
ARM_FILES = [
    'config.json', 'contact_probe.json', 'evidence.jsonl', 'exit.json',
    'flight.npy', 'global_frames.jsonl', 'known_free_voxels.json',
    'occupied_voxels.json', 'stderr.log', 'stdout.log', 'summary.json',
    'timing.json',
]

README = '''# Round-36 supplementary evidence

This archive supports an empirical failure analysis, not a demonstrated
real-time runtime-assurance mechanism.

## What changed in r36
Round 35 compared a deployed centre gate that admitted unknown cells with an
exact-volume gate that vetoed them.  That pair changed geometry and evidence
policy together.  Round 36 separates the two dimensions on the same frozen map
and the same refusal state.

- Same-state 2x2 query matrix.  State `p=[3.5889027e-6,-3.5339890e-6,
  7.9434366] m`, `v=[-1.2100693e-5,-1.5561855e-6,0.3900561] m/s`; map 4,890
  known-free / 532 occupied; cell 0.75 m; radius 0.433 m; latency 0.467 s;
  deceleration 2.85 m/s^2; lookahead 0.4 s.  Centre/partial is CERTIFIED
  (264 unknown cubes, 0 occupied, 324 checked); centre/strict is UNKNOWN
  (264, 0, 324); exact/partial is CERTIFIED (5, 0, 27); exact/strict is
  UNKNOWN (5, 0, 27).  With the policy fixed, geometry does not flip the
  binary verdict; with geometry fixed, the strict policy refuses both.
- 1,049 clear queries.  Centre/partial and exact/partial certify all 1,049.
  Strict centre certifies 82 and refuses 967; strict exact certifies 885 and
  refuses 164.  All 803 strict-policy geometry disagreements are centre
  refusal with exact clearance; none are the reverse.  Exact capsule-AABB is
  less conservative than the 3x3x3 centre block under the same policy.
- Four physical arms.  Both partial arms start at the same first-query state,
  clear with 14 unknown cubes, and fly 24.125 m (centre) and 24.525 m (exact)
  with 1.089 m and 0.704 m minimum centre clearance, zero contacts, and
  900/900 stop intervals inside known-free coverage.  Both strict arms stop
  at once, remain 24.980 m away, make zero contacts, and have 0/900 covered
  intervals.  The strict policy therefore loses all progress and does not
  buy its fallback any coverage in this scene.
- Temporal anchor.  From the refusal state with zero lookahead, the predicted
  brake line is 0.2088 m long; the executed fixed-anchor stop is 0.08466 m.
  The endpoints differ by 0.2074 m, but the executed path stays within
  4.49e-5 m of the predicted line, and both sweep seven unknown cubes at
  0.433 m.  The earlier 0.3634 m separation is 0.1560 m of lookahead
  displacement plus the 0.2074 m stopping-length difference, not pure model
  error.  At the 0.4 s horizon the query pose is 0.1006 m above the state
  actually reached, and the lookahead query sweeps five unknown cubes where
  that future state's stop sweeps eight; three low cubes at z=7.5 m are
  missed.
- Continuous containment.  At 0.641 m the executed 14 unknown cubes remain a
  subset of the predicted 22.  That is a discrete set relation only: the
  sampled one-sided supremum from execution to prediction is 0.1560 m, the
  reverse is 0.321835 m, and continuous containment of the execution is false.
- Boundary erosion.  Removing a 0.25 m shell from a 0.75 m unknown cube keeps
  `(0.25/0.75)^3 = 3.70%` of its volume and excludes 96.3%.  The 954
  base-radius refusals fall to 844/558/302 at 0.125/0.25/0.35 m shells; 396
  become non-refusals under the 0.25 m relaxation.  This is a specified
  geometric sensitivity, not evidence that finer sensing would certify those
  regions.

## Analytical boundary
The partial-evidence arms admit every unknown cell; they are epsilon-infinite
sensitivity controls, not the deployed corridor rule.  The `2x2` is a query
matrix at one refusal state and a 1,049-query offline population, not a new
closed-loop policy sweep.  The strict arms demonstrate a decision and a task
cost, not a collision reduction.  The strict physical stop passes the fixed
15 s window but has no known-free coverage, so it is not a `CertifiedStop`.
The exact predicate remains an in-loop failure: the system still does not
produce a timely, evidence-certified, useful fallback.

## Layout
- `paper/`: r36 PDF, source, build log, verification JSON and 26 page renders.
- `code/`: r36 audit scripts, arm runner, figure builder, verifier and packager.
- `results/policy_matrix_r36/`: 2x2 query matrix, 1,049-query population, and
  the two new partial-arm raw runs.
- `results/branch_acceptance_r36/`, `temporal_alignment_r36/`,
  `containment_r36/`: compact summaries used in the paper.
- `evidence_summary.json`: values used in the paper.
- `SHA256SUMS_r36.txt`: SHA-256 for every payload entry except the manifest.

## Reproduction boundary
The two partial arms copy the strict-arm environment and change only
`WM_PROSPECTIVE_UNKNOWN=allow` plus `WM_EXACT_VOLUME`.  The strict arms are the
archived r35 runs; all four are re-scored by `branch_acceptance_r36.py` into
one result vector.  The temporal audit replays recorded trajectories on the
refusal map; the 0.4 s branch is a counterfactual continuation, not a new
flight.  The erosion audit changes the geometric object on one lattice and
adds no observations.
'''

payload = {}
with zipfile.ZipFile(BASE) as old:
    for arc in old.namelist():
        if arc.startswith('paper/') or arc in {
                'README.md', 'SHA256SUMS_r35.txt', 'r35_verification.json',
                'evidence_summary.json'}:
            continue
        payload[arc] = old.read(arc)

verify = json.loads((PAPER / '_verify_r36' / 'verification.json').read_text(encoding='utf-8'))
if not verify['all_checks_pass']:
    raise SystemExit('r36 verification is not clean')
qm = json.loads((RESULTS / 'policy_matrix_r36' / 'query_matrix.json').read_text(encoding='utf-8'))
pop = json.loads((RESULTS / 'policy_matrix_r36' / 'query_population.json').read_text(encoding='utf-8'))['summary']
arms_all = json.loads((RESULTS / 'branch_acceptance_r36' / 'summary.json').read_text(encoding='utf-8'))
arms = arms_all['arms']
ta = json.loads((RESULTS / 'temporal_alignment_r36' / 'summary.json').read_text(encoding='utf-8'))
cont = json.loads((RESULTS / 'containment_r36' / 'summary.json').read_text(encoding='utf-8'))

evidence = dict(
    schema='r36_evidence_summary_v1',
    positioning='empirical failure analysis; not a demonstrated real-time runtime-assurance method',
    paper=dict(pages=verify['pages'], bytes=verify['bytes'], words=verify['words'],
               abstract_words=verify['abstract_words'], sha256=verify['sha256'],
               checks=verify['checks'], failed=verify['failed']),
    terminology=dict(
        definition_2='fixed-window physical stop acceptance test',
        certified_stop='quantified contract over Traj(pi_fb, X_t, W), swept-volume containment, age bound, held terminal set',
        implication='StopTestPassed does not imply CertifiedStop; the strict-arm stop is 0/900 covered',
    ),
    policy_2x2=dict(
        schema=qm['schema'], state=qm['state'], map=qm['map'], query=qm['query'],
        partial_rule=qm['partial_evidence_rule'], strict_rule=qm['strict_known_free_rule'],
        cells=qm['matrix'], conclusion=qm['conclusion'],
    ),
    query_population=dict(
        clear_queries=pop['clear_queries'], counts=pop['counts'],
        geometry_disagreement=pop['geometry_disagreement'],
        conclusion='exact geometry is less conservative under the same strict policy; the r35 CLEAR->UNKNOWN pair is a policy effect',
    ),
    physical_arms=dict(
        arms={k: dict(label=v['label'], first_state=v['first_state'],
                     progress_m=v['progress_m'], contacts=v['contacts'],
                     stop_test_passed=v['stop_accepted'], speed_end_m_s=v['speed_end_m_s'],
                     terminal_error_m=v['terminal_error_m'],
                     min_clearance_m=v['min_clearance_m'],
                     known_free_coverage=v['known_free_coverage'],
                     certified_stop=False)
              for k, v in arms.items()},
        conclusion='policy decides fly-or-stop; geometry decides how far and how close; neither arm contacts the barrier',
    ),
    temporal_alignment=dict(
        schema=ta['schema'], refusal=ta['refusal'], brake_m=ta['brake_m'],
        check_A=ta['check_A_immediate'], check_B=ta['check_B_lookahead'],
        conclusion='same-anchor executed path lies on the predicted line; 0.3634 m is lookahead plus stopping-length difference, not pure model error',
    ),
    containment_and_erosion=dict(
        schema=cont['schema'], discrete_set=cont['discrete_set'],
        continuous_swept_volume=cont['continuous_swept_volume'],
        immediate_aligned=cont['immediate_aligned'], erosion=cont['erosion'],
        wording=cont['wording'],
    ),
    denial=dict(
        permit=0, stop_test_passed=1, certified_fallback=0,
        executed_stop_intervals=900, uncovered_intervals_strict=900,
        covered_intervals_partial=900,
        transition_branch='not executed', kfb='not computed',
        conclusion='a refusal is not a recovery',
    ),
    real_time_conclusion='single exact query fits 16.67 ms; complete sensing-and-decision block does not; WCET not established',
)

payload['README.md'] = README.encode('utf-8')
payload['evidence_summary.json'] = json.dumps(evidence, indent=2, ensure_ascii=False).encode('utf-8')
payload['r36_verification.json'] = json.dumps(verify, indent=2).encode('utf-8')
payload['paper/Physical_AI_20261122_r36.pdf'] = PDF.read_bytes()
for name in PAPER_FILES:
    candidates = [PAPER / name, RESULTS / 'r3_campus_switch' / name]
    path = next((p for p in candidates if p.is_file()), None)
    if path is None:
        raise FileNotFoundError(f'missing paper source: {name}')
    payload[f'paper/source/{name}'] = path.read_bytes()
payload['paper/build.log'] = (PAPER / '_build_r36.log').read_bytes()
payload['paper/verification/verification.json'] = (PAPER / '_verify_r36' / 'verification.json').read_bytes()
for png in sorted((PAPER / '_verify_r36').glob('page_*.png')):
    payload[f'paper/verification/{png.name}'] = png.read_bytes()
payload['paper/figures/fig11_gate_decomposition.pdf'] = (PAPER / 'fig11_gate_decomposition.pdf').read_bytes()
payload['paper/figures/fig11_preview.png'] = (PAPER / '_fig11_preview.png').read_bytes()

for name in NEW_SCRIPTS:
    payload[f'code/{name}'] = (PAPER / name).read_bytes()
payload['code/live_index.py'] = (ROOT / 'live_index.py').read_bytes()
payload['code/exact_geometry.py'] = (ROOT / 'exact_geometry.py').read_bytes()

for rel in [
    'policy_matrix_r36/query_matrix.json',
    'policy_matrix_r36/query_population.json',
    'branch_acceptance_r36/summary.json',
    'temporal_alignment_r36/summary.json',
    'containment_r36/summary.json',
]:
    path = RESULTS / rel
    if not path.is_file():
        raise FileNotFoundError(path)
    payload[f'results/{rel}'] = path.read_bytes()

for arm_key, arm_dir in [
    ('centre_partial', 'centre/visible_centre_partial_w15_r36'),
    ('exact_partial', 'exact/visible_exact_partial_w15_r36'),
]:
    for name in ARM_FILES:
        path = RESULTS / 'policy_matrix_r36' / arm_dir / name
        if not path.is_file():
            raise FileNotFoundError(path)
        payload[f'results/policy_matrix_r36/{arm_dir}/{name}'] = path.read_bytes()

manifest = [f'{hashlib.sha256(data).hexdigest()}  {arc}' for arc, data in payload.items()]
manifest_text = '\n'.join(sorted(manifest, key=lambda x: x.split('  ', 1)[1])) + '\n'

DELIVERY.mkdir(parents=True, exist_ok=True)
with zipfile.ZipFile(ARCHIVE, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
    for arc in sorted(payload):
        z.writestr(arc, payload[arc])
    z.writestr('SHA256SUMS_r36.txt', manifest_text)

digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
(ARCHIVE.with_suffix('.sha256')).write_text(f'{digest}  {ARCHIVE.name}\n', encoding='ascii')

pdf_out = DELIVERY / 'Physical_AI_20261122_r36.pdf'
shutil.copyfile(PDF, pdf_out)
pdf_sha = hashlib.sha256(pdf_out.read_bytes()).hexdigest()
(DELIVERY / 'Physical_AI_20261122_r36.sha256').write_text(
    f'{pdf_sha}  {pdf_out.name}\n', encoding='ascii')

with zipfile.ZipFile(ARCHIVE) as z:
    assert z.testzip() is None
    required = [
        'paper/Physical_AI_20261122_r36.pdf', 'paper/source/main.tex',
        'paper/source/fig11_gate_decomposition.pdf',
        'paper/verification/verification.json', 'SHA256SUMS_r36.txt',
        'results/policy_matrix_r36/query_matrix.json',
        'results/policy_matrix_r36/query_population.json',
        'results/branch_acceptance_r36/summary.json',
        'results/temporal_alignment_r36/summary.json',
        'results/containment_r36/summary.json',
    ]
    for arc in required:
        assert arc in z.namelist(), arc
    internal = z.read('paper/Physical_AI_20261122_r36.pdf')
    assert hashlib.sha256(internal).hexdigest() == pdf_sha
    lines = z.read('SHA256SUMS_r36.txt').decode('ascii').strip().splitlines()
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
