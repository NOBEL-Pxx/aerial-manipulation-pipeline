"""Build the round-35 supplementary archive.

Round 35 adds three evidence blocks to the r34 payload: the predicted-versus-
executed stop-sweep set comparison, the paired gate branch at the first visible
decision state, and the voxel-resolution sensitivity of the 954 offline
refusals.  The r34 payload is carried forward from its archive.
"""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
RESULTS = ROOT / 'results'
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
BASE = DELIVERY / 'Physical_AI_supplementary_20261121_r34.zip'
ARCHIVE = DELIVERY / 'Physical_AI_supplementary_20261121_r35.zip'
PDF = PAPER / 'main.pdf'

PAPER_FILES = [
    'main.tex', 'add_identify.tex', 'add_contract.tex', 'app_formal.tex',
    'fig2_three_verdicts.pdf', 'fig5_vehicle.pdf', 'fig7_airframe.jpg',
    'fig4_clearance_timeline.pdf', 'fig8_falsefree.pdf', 'fig9_stop_events.pdf',
    'fig10_braking_cells.pdf', 'fig9_spec_impl.pdf',
]
NEW_SCRIPTS = [
    'compare_stop_sweep_r35.py', 'run_exact_branch_r35.py',
    'compare_gate_branches_r35.py', 'audit_resolution_r35.py',
    'inspect_r35.py', 'make_r35_package.py',
]
BRANCH_RUN_FILES = [
    'config.json', 'contact_probe.json', 'evidence.jsonl', 'exit.json',
    'flight.npy', 'known_free_voxels.json', 'occupied_voxels.json',
    'stderr.log', 'stdout.log', 'summary.json', 'timing.json',
]

README = '''# Round-35 supplementary evidence

This archive supports an empirical failure analysis, not a demonstrated
real-time runtime-assurance mechanism.

## What changed in r35
Round 34 established the negative result: an exact-volume gate refuses the
visible mission at segment 306, the 15 s stop passes the fixed-window physical
acceptance test, and all 900 executed stop intervals lack known-free coverage.
Round 35 asks what that result means for the fallback and for the predicate.

- Predicted versus executed stop sweep.  At 0.433 m the gate's predicted brake
  line intersects 5 unlabelled cubes; the executed fixed-anchor stop intersects
  7.  The sets share 4, the execution has 3 the prediction misses
  (`(-0.75,0,7.5)`, `(0,0.75,7.5)`, `(0.75,0,7.5)`), and the prediction has 1
  the execution misses (`(0,0,9.0)`).  The prediction is 0.2088 m long and rises
  0.2088 m; the executed stop is 0.08466 m long, rises 0.001466 m, and ends
  0.3634 m from the predicted endpoint.  At 0.641 m the executed 14 cubes are a
  subset of the predicted 22.  The 5 versus 7 counts are two different
  geometries, not a conservative-coverage inequality.
- Paired gate branch.  The deployed two-tier centre gate and the exact gate see
  the same first map (4,890 known-free / 532 occupied), the same pose and the
  same `clear` guarded verdict.  The centre gate then flies 24.599 m to a
  barrier halt with 0.877 m minimum centre clearance and no contact.  The exact
  gate returns `unknown` on the prospective query, stops at once with zero
  horizontal progress, and also makes no contact.  The exact predicate changes
  the decision and loses mission progress; the pair shows no physical benefit.
- Denial is not recovery.  The empirical conjunction is `Permit = 0`,
  `StopTestPassed = 1`, `CertifiedFallback = 0`.  The transition branch of (B)
  is not executed and the set of states with a certified fallback is not
  computed.
- Resolution sensitivity of the 954 refusals.  Coarsening the lattice to 1.5 m
  refuses all 1,049 clear queries; subdividing labels to 0.375 m leaves 954
  unchanged because no new labels are created.  Eroding a 0.125/0.25/0.35 m
  outer shell leaves 844/558/302 refusals.  Median penetration is 0.3249 m and
  the 90th percentile 0.5797 m.  These are boundary proxies, not a re-voxelized
  map or a second flight.
- Timing attribution is bounded.  The 282.6 and 67.4 ms maxima still do not
  reproduce; six repeats give 0.59 and 2.25 ms and no call above 5 ms.  The
  events are consistent with a host-scheduling transient, but no scheduler or
  performance trace was collected, so preemption is a hypothesis rather than an
  identified cause.  Full observed maxima remain in Table XIV; no WCET bound is
  established.

## Retained evidence
The r34 payload remains: the fixed-window physical stop acceptance test,
`CertifiedStop` reserved for the quantified contract, the 900/900 uncovered
stop audit, the 7/14 unlabelled-cube counts at 0.433/0.641 m, the 6.643 m
uncertified climb, the 1,415 ms cold start, and the 168.6 ms decision block
(166.0 ms sensing).  Earlier rounds remain in `results/`.

## Layout
- `paper/`: r35 PDF, source, build log, verification JSON and 25 page renders.
- `code/`: audit scripts, branch runners, verification and package builders.
- `results/`: raw runs and summaries, including `exact_gate_audit_r35/`,
  `gate_branch_r35/`, `continuous_volume_r35/`, and the r35 branch rerun.
- `evidence_summary.json`: compact values used in the paper.
- `SHA256SUMS_r35.txt`: SHA-256 for every payload entry except the manifest.

## Reproduction boundary
The stop-sweep comparison replays a recorded 901-frame stop on the refusal-time
map.  The branch pair is one scene and one seed; the centre arm is an archived
run of the same config and the exact arm is the new rerun with only
`WM_EXACT_VOLUME=1` changed.  The resolution audit is a boundary proxy on the
same lattice.  No certified fallback, no task progress under the strict gate,
and no end-to-end real-time guarantee is claimed.
'''

payload = {}
with zipfile.ZipFile(BASE) as old:
    for arc in old.namelist():
        if arc.startswith('paper/') or arc in {
                'README.md', 'SHA256SUMS_r34.txt', 'r34_verification.json',
                'evidence_summary.json'}:
            continue
        payload[arc] = old.read(arc)

verify = json.loads((PAPER / '_verify_r35' / 'verification.json').read_text(encoding='utf-8'))
sweep = json.loads((RESULTS / 'exact_gate_audit_r35' / 'summary.json').read_text(encoding='utf-8'))
branch = json.loads((RESULTS / 'gate_branch_r35' / 'branch.json').read_text(encoding='utf-8'))
res = json.loads((RESULTS / 'continuous_volume_r35' / 'resolution.json').read_text(encoding='utf-8'))
timeline = json.loads((RESULTS / 'exact_gate_audit_r34' / 'timeline.json').read_text(encoding='utf-8'))
tail = json.loads((RESULTS / 'exact_tail_r34' / 'summary.json').read_text(encoding='utf-8'))

r_env = sweep['audit']['r_env']
r_wide = sweep['audit']['r_env_eps']
centre = branch['centre']['outcome']
exact = branch['exact']['outcome']
prospective = branch['exact']['prospective']

evidence = dict(
    schema='r35_evidence_summary_v1',
    positioning='empirical failure analysis; not a demonstrated real-time runtime-assurance method',
    paper=dict(pages=verify['pages'], bytes=verify['bytes'], words=verify['words'],
               abstract_words=verify['abstract_words'], sha256=verify['sha256'],
               checks=verify['checks']),
    terminology=dict(
        definition_2='fixed-window physical stop acceptance test',
        certified_stop='quantified contract over Traj(pi_fb, X_t, W), swept-volume containment, age bound, held terminal set',
        implication='StopTestPassed does not imply CertifiedStop',
    ),
    stop_sweep_match=dict(
        schema=sweep['schema'],
        refusal_index=sweep['refusal_index'],
        predicted_brake_m=sweep['prediction']['length_m'],
        executed_length_m=sweep['execution']['length_m'],
        executed_rise_m=sweep['execution']['rise_m'],
        predicted_rise_m=sweep['execution']['predicted_rise_m'],
        endpoint_distance_m=sweep['execution']['endpoint_distance_m'],
        max_distance_to_prediction_m=sweep['execution']['max_distance_to_prediction_m'],
        r_env=dict(radius_m=r_env['radius_m'], predicted=r_env['predicted_unknown'],
                   executed=r_env['executed_unknown'], intersection=r_env['intersection'],
                   missed_by_prediction=r_env['missed_by_prediction'],
                   predicted_only=r_env['predicted_only']),
        r_env_eps=dict(radius_m=r_wide['radius_m'], predicted=r_wide['predicted_unknown'],
                       executed=r_wide['executed_unknown'], intersection=r_wide['intersection'],
                       missed_by_prediction=r_wide['missed_by_prediction'],
                       predicted_only=r_wide['predicted_only']),
        conclusion='prediction and execution are different geometric objects; 5 versus 7 is not a containment inequality',
    ),
    gate_branch=dict(
        schema=branch['schema'],
        same_first_map=branch['same_first_map'],
        first_map=branch['centre']['first_map'],
        same_first_pose=branch['same_first_pose'],
        same_guarded_verdict=branch['same_guarded_verdict'],
        decisive_verdict=branch['decisive_verdict'],
        decisive_verdict_differs=branch['decisive_verdict_differs'],
        centre=dict(result=centre['result'], horizontal_progress_m=centre['horizontal_progress_m'],
                    min_centre_clearance_m=centre['min_centre_clearance_m'],
                    contact_events=centre['contact_events']),
        exact=dict(result=exact['result'], horizontal_progress_m=exact['horizontal_progress_m'],
                   min_centre_clearance_m=exact['min_centre_clearance_m'],
                   contact_events=exact['contact_events'], speed_end_m_s=exact['speed_end_m_s'],
                   anchor_error_m=exact['anchor_error_m'], drift_m=exact['drift_m'],
                   prospective_unknown_cells=prospective['unknown_cells'],
                   prospective_verdict=prospective['verdict']),
        conclusion='decision change, not a safety improvement',
    ),
    denial=dict(
        permit=0, stop_test_passed=1, certified_fallback=0,
        executed_stop_intervals=900, uncovered_intervals=900,
        transition_branch='not executed', kfb='not computed',
        conclusion='a refusal is not a recovery',
    ),
    resolution_sensitivity=dict(
        schema=res['schema'], clear_queries=res['clear_queries'],
        base_refusals=res['base_refusals'],
        coarse_1p5_refusals=res['coarse_1p5_refusals'],
        fine_0p375_refusals=res['fine_0p375_refusals'],
        erosion_refusals=res['erosion_refusals'],
        penetration_quantiles=res['penetration_m']['quantiles'],
        note='boundary proxies on one lattice; not a re-voxelized map or a second flight',
    ),
    timing=dict(
        original_max_ms=[282.5789, 67.3806],
        repeat_max_ms=[0.59, 2.25],
        calls=[32397, 32400], no_call_above_5ms=True,
        attribution='consistent with a host-scheduling transient; no scheduler trace; preemption a hypothesis',
        wcet='not established',
    ),
    takeoff_timeline=timeline,
    retained_r34_tail=tail,
    real_time_conclusion='single exact query fits 16.67 ms; complete sensing-and-decision block does not; WCET not established',
)

payload['README.md'] = README.encode('utf-8')
payload['evidence_summary.json'] = json.dumps(evidence, indent=2, ensure_ascii=False).encode('utf-8')
payload['r35_verification.json'] = json.dumps(verify, indent=2).encode('utf-8')
payload['paper/Physical_AI_20261121_r35.pdf'] = PDF.read_bytes()
for name in PAPER_FILES:
    candidates = [PAPER / name, RESULTS / 'r3_campus_switch' / name]
    path = next((p for p in candidates if p.is_file()), None)
    if path is None:
        raise FileNotFoundError(f'missing paper source: {name}')
    payload[f'paper/source/{name}'] = path.read_bytes()
payload['paper/build.log'] = (PAPER / '_build_r35.log').read_bytes()
payload['paper/verification/verification.json'] = (PAPER / '_verify_r35' / 'verification.json').read_bytes()
for png in sorted((PAPER / '_verify_r35').glob('page_*.png')):
    payload[f'paper/verification/{png.name}'] = png.read_bytes()

for name in NEW_SCRIPTS:
    payload[f'code/{name}'] = (PAPER / name).read_bytes()
payload['code/live_index.py'] = (ROOT / 'live_index.py').read_bytes()

payload['results/exact_gate_audit_r35/summary.json'] = (RESULTS / 'exact_gate_audit_r35' / 'summary.json').read_bytes()
payload['results/gate_branch_r35/branch.json'] = (RESULTS / 'gate_branch_r35' / 'branch.json').read_bytes()
payload['results/continuous_volume_r35/resolution.json'] = (RESULTS / 'continuous_volume_r35' / 'resolution.json').read_bytes()
payload['results/exact_branch_r35/PREREG.json'] = (RESULTS / 'exact_branch_r35' / 'PREREG.json').read_bytes()
for name in BRANCH_RUN_FILES:
    path = RESULTS / 'exact_branch_r35' / 'visible_exact_la04_w15_r35' / name
    payload[f'results/exact_branch_r35/visible_exact_la04_w15_r35/{name}'] = path.read_bytes()

manifest = [f'{hashlib.sha256(data).hexdigest()}  {arc}' for arc, data in payload.items()]
manifest_text = '\n'.join(sorted(manifest, key=lambda x: x.split('  ', 1)[1])) + '\n'

DELIVERY.mkdir(parents=True, exist_ok=True)
with zipfile.ZipFile(ARCHIVE, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
    for arc in sorted(payload):
        z.writestr(arc, payload[arc])
    z.writestr('SHA256SUMS_r35.txt', manifest_text)

digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
(DELIVERY / 'Physical_AI_supplementary_20261121_r35.sha256').write_text(
    f'{digest}  {ARCHIVE.name}\n', encoding='ascii')

with zipfile.ZipFile(ARCHIVE) as z:
    assert z.testzip() is None
    required = [
        'paper/Physical_AI_20261121_r35.pdf', 'paper/source/main.tex',
        'paper/verification/verification.json', 'SHA256SUMS_r35.txt',
        'results/exact_gate_audit_r35/summary.json',
        'results/gate_branch_r35/branch.json',
        'results/continuous_volume_r35/resolution.json',
    ]
    for arc in required:
        assert arc in z.namelist(), arc
    internal = z.read('paper/Physical_AI_20261121_r35.pdf')
    assert hashlib.sha256(internal).hexdigest() == hashlib.sha256(PDF.read_bytes()).hexdigest()
    manifest_lines = z.read('SHA256SUMS_r35.txt').decode('ascii').strip().splitlines()
    bad = []
    for line in manifest_lines:
        sha, arc = line.split('  ', 1)
        if hashlib.sha256(z.read(arc)).hexdigest() != sha:
            bad.append(arc)
    files = len(z.namelist())

print(json.dumps({'archive': str(ARCHIVE), 'sha256': digest, 'files': files,
                  'bytes': ARCHIVE.stat().st_size, 'manifest_entries': len(manifest_lines),
                  'manifest_mismatches': bad}, indent=2))
