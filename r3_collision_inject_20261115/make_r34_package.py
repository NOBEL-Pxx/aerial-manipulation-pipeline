"""Build the round-34 supplementary archive.

Round 34 carries the r33/r32 payload forward and adds: the repeated tail
diagnosis, the independent exact-cube audit of the new in-loop stop, the
takeoff/authorization timeline, the renamed stop acceptance test, and the r34
PDF with its page-level verification.
"""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
RESULTS = ROOT / 'results'
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
BASE = DELIVERY / 'Physical_AI_supplementary_20261121_r33.zip'
ARCHIVE = DELIVERY / 'Physical_AI_supplementary_20261121_r34.zip'
PDF = PAPER / 'main.pdf'

PAPER_FILES = [
    'main.tex', 'add_identify.tex', 'add_contract.tex', 'app_formal.tex',
    'fig2_three_verdicts.pdf', 'fig5_vehicle.pdf', 'fig7_airframe.jpg',
    'fig4_clearance_timeline.pdf', 'fig8_falsefree.pdf', 'fig9_stop_events.pdf',
    'fig10_braking_cells.pdf', 'fig9_spec_impl.pdf',
]
NEW_SCRIPTS = [
    'exact_geometry.py', 'audit_exact_latency.py', 'run_exact_gate_r33.py',
    'measure_exact_coldstart.py', 'diagnose_exact_tail_r34.py',
    'audit_exact_gate_stop_r34.py', 'audit_exact_gate_timeline_r34.py',
    'inspect_r34.py', 'make_r34_package.py',
]

README = '''# Round-34 supplementary evidence

This archive supports an empirical failure analysis, not a demonstrated
real-time runtime-assurance mechanism.

## What changed in r34
Round 33 put the exact volume predicate into the loop.  Round 34 separates the
three things that run left conflated: a physical stop acceptance test, a
contract-level `CertifiedStop`, and a worst-case execution-time claim.

- `Definition 2` is now the **fixed-window physical stop acceptance test**.
  `CertifiedStop` is reserved for the quantified contract in (B), which
  requires every fallback trajectory's swept volume to lie in known-free space
  with a valid age bound and a held terminal set.
- The new exact-gate stop is audited on its own frozen map.  All 900 intervals
  of the 901-frame stop intersect unlabelled cubes: 7 at 0.433 m and 14 at
  0.641 m, nearest face 68.437 mm; no occupied cube is intersected.  The stop
  passes Definition 2 and is not a `CertifiedStop`.
- The two reported maxima, 282.6 and 67.4 ms, did not reproduce.  Three repeats
  of each scan (32,397 interval and 32,400 stop calls) give maxima 0.59 and
  2.25 ms, with no call above 5 ms.  The same frames at 0.641 m cost 0.80 and
  0.52 ms.  The spikes are therefore consistent with host preemption rather than
  geometric work, but this still does not establish a worst-case bound.
- The takeoff/authorization timeline is explicit.  The first logged frame is
  t = 3.850 s at z = 1.300 m; the first gate decision is the refusal at
  t = 8.933 s and z = 7.943 m, so 6.643 m is climbed before any verdict.  The
  scope is `MissionLegs`; takeoff is outside the contract and no independent
  takeoff guard is claimed.  The run does not timestamp compilation or arming,
  so `t_compiled < t_armed <= t_first_motion` is not established.

## Retained evidence
The r32/r33 payload remains: 532 / 954 clear queries denied at 0.433 / 0.641 m,
3,642 / 27,410 failing intervals, 5,197 / 27,478 failing stop sweeps, the
1.4 mm endpoint-evidence handover, the 3/4 online and 2/4 fixture stop audit,
the 0.339 ms single exact query, the 168.6 ms decision block (166.0 ms sensing),
and the 1,415 ms fresh-cache cold start.

## Layout
- `paper/`: r34 PDF, source, build log, verification JSON and 24 page renders.
- `code/`: controller snapshots, audit scripts and package builders.
- `results/`: raw runs and audit summaries, including `exact_tail_r34/`,
  `exact_gate_audit_r34/`, and the retained `exact_gate_r33/`.
- `evidence_summary.json`: compact values used in the paper.
- `SHA256SUMS_r34.txt`: SHA-256 for every payload entry except the manifest.

## Reproduction boundary
The volume audits replay recorded maps and trajectories.  The exact gate has
flown in one visible scene and one seed, and it refuses at takeoff; no other
refusal state was re-flown under the exact predicate.  The time split is one
depth pass in 308 frames.  The fallback reachable set is still not certified,
the 0.75 m lattice with whole-cell unknown handling remains part of the refusal
cause, and no worst-case execution-time proof is offered.
'''

payload = {}
with zipfile.ZipFile(BASE) as old:
    for arc in old.namelist():
        if arc.startswith('paper/') or arc in {
                'README.md', 'SHA256SUMS_r33.txt', 'r33_verification.json',
                'evidence_summary.json'}:
            continue
        payload[arc] = old.read(arc)

verify = json.loads((PAPER / '_verify_r34' / 'verification.json').read_text(encoding='utf-8'))
gate = json.loads((RESULTS / 'exact_gate_r33' / 'visible_exact_la04_w15b' / 'summary.json').read_text(encoding='utf-8'))
cold = json.loads((RESULTS / 'exact_coldstart_r33' / 'summary.json').read_text(encoding='utf-8'))
tail = json.loads((RESULTS / 'exact_tail_r34' / 'summary.json').read_text(encoding='utf-8'))
audit = json.loads((RESULTS / 'exact_gate_audit_r34' / 'summary.json').read_text(encoding='utf-8'))
timeline = json.loads((RESULTS / 'exact_gate_audit_r34' / 'timeline.json').read_text(encoding='utf-8'))

stop_window = next(e for e in gate['events'] if e['kind'] == 'certified_stop_window')
refusal = next(e for e in gate['events'] if e['kind'] == 'stop_entered')

evidence = dict(
    schema='r34_evidence_summary_v1',
    positioning='empirical failure analysis; not a demonstrated real-time runtime-assurance method',
    paper=dict(pages=verify['pages'], bytes=verify['bytes'], words=verify['words'],
               abstract_words=verify['abstract_words'], sha256=verify['sha256'],
               checks=verify['checks']),
    terminology=dict(
        definition_2='fixed-window physical stop acceptance test',
        certified_stop='quantified contract over Traj(pi_fb, X_t, W), swept-volume containment, age bound, held terminal set',
        implication='StopTestPassed does not imply CertifiedStop',
    ),
    closed_loop_exact_gate=dict(
        case='visible_exact_la04_w15b', seed=gate['seed'], frames=gate['timing']['frames'],
        result=gate['result'], passed=gate['passed'],
        refusal=dict(segment=refusal['segment'], speed_m_s=refusal['velocity'][2],
                     clearance_m=gate['obstacle_min_center_clearance_m']),
        stop=dict(window_s=stop_window['window_s'], speed_end_m_s=stop_window['speed_end_m_s'],
                  anchor_error_m=stop_window['anchor_error_end_m'],
                  drift_m=stop_window['drift_after_entry_m'],
                  contact_events=0, horizontal_progress_m=0.0),
        stop_query_ms=gate['timing']['stop_query']['p50'],
        decision_block_ms=gate['timing']['gate_block']['p50'],
        sensing_total_ms=gate['timing']['sense_total']['p50'],
        gate_overruns=gate['timing']['gate_overruns'],
        note='one scene, one seed; refusal at takeoff; no task progress',
    ),
    exact_gate_stop_audit=audit,
    exact_tail_repetition=tail,
    takeoff_timeline=timeline,
    exact_coldstart=cold,
    real_time_conclusion='single exact query fits 16.67 ms; complete sensing-and-decision block does not; WCET not established',
)

payload['README.md'] = README.encode('utf-8')
payload['evidence_summary.json'] = json.dumps(evidence, indent=2, ensure_ascii=False).encode('utf-8')
payload['r34_verification.json'] = json.dumps(verify, indent=2).encode('utf-8')
payload['paper/Physical_AI_20261121_r34.pdf'] = PDF.read_bytes()
for name in PAPER_FILES:
    candidates = [PAPER / name, RESULTS / 'r3_campus_switch' / name]
    path = next((p for p in candidates if p.is_file()), None)
    if path is None:
        raise FileNotFoundError(f'missing paper source: {name}')
    payload[f'paper/source/{name}'] = path.read_bytes()
payload['paper/build.log'] = (PAPER / '_build_r34.log').read_bytes()
payload['paper/verification/verification.json'] = (PAPER / '_verify_r34' / 'verification.json').read_bytes()
for png in sorted((PAPER / '_verify_r34').glob('page_*.png')):
    payload[f'paper/verification/{png.name}'] = png.read_bytes()

for name in NEW_SCRIPTS:
    payload[f'code/{name}'] = (PAPER / name).read_bytes()
payload['code/live_index.py'] = (ROOT / 'live_index.py').read_bytes()

payload['results/exact_tail_r34/summary.json'] = (RESULTS / 'exact_tail_r34' / 'summary.json').read_bytes()
payload['results/exact_gate_audit_r34/summary.json'] = (RESULTS / 'exact_gate_audit_r34' / 'summary.json').read_bytes()
payload['results/exact_gate_audit_r34/timeline.json'] = (RESULTS / 'exact_gate_audit_r34' / 'timeline.json').read_bytes()

manifest = [f'{hashlib.sha256(data).hexdigest()}  {arc}' for arc, data in payload.items()]
manifest_text = '\n'.join(sorted(manifest, key=lambda x: x.split('  ', 1)[1])) + '\n'

DELIVERY.mkdir(parents=True, exist_ok=True)
with zipfile.ZipFile(ARCHIVE, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
    for arc in sorted(payload):
        z.writestr(arc, payload[arc])
    z.writestr('SHA256SUMS_r34.txt', manifest_text)

digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
(DELIVERY / 'Physical_AI_supplementary_20261121_r34.sha256').write_text(
    f'{digest}  {ARCHIVE.name}\n', encoding='ascii')

with zipfile.ZipFile(ARCHIVE) as z:
    assert z.testzip() is None
    assert 'paper/Physical_AI_20261121_r34.pdf' in z.namelist()
    assert 'SHA256SUMS_r34.txt' in z.namelist()
    internal = z.read('paper/Physical_AI_20261121_r34.pdf')
    assert hashlib.sha256(internal).hexdigest() == hashlib.sha256(PDF.read_bytes()).hexdigest()
    manifest_lines = z.read('SHA256SUMS_r34.txt').decode('ascii').strip().splitlines()
    bad = []
    for line in manifest_lines:
        sha, arc = line.split('  ', 1)
        if hashlib.sha256(z.read(arc)).hexdigest() != sha:
            bad.append(arc)
    files = len(z.namelist())

print(json.dumps({'archive': str(ARCHIVE), 'sha256': digest, 'files': files,
                  'bytes': ARCHIVE.stat().st_size, 'manifest_entries': len(manifest_lines),
                  'manifest_mismatches': bad}, indent=2))
