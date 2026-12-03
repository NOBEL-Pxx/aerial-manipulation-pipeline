"""Build the round-33 supplementary archive.

Round 33 carries the r32 payload forward and adds the exact-predicate
operating-radius timing, the in-loop exact-gate flight, the cold-start
measurement, the r33 PDF and its page-level verification.  The r31/r32
centre-predicate material remains in the archive because it is the historical
control, not because it supports the current volume claims.
"""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
RESULTS = ROOT / 'results'
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
BASE_R32 = DELIVERY / 'Physical_AI_supplementary_20261121_r32.zip'
ARCHIVE = DELIVERY / 'Physical_AI_supplementary_20261121_r33.zip'
PDF = PAPER / 'main.pdf'

PAPER_FILES = [
    'main.tex', 'add_identify.tex', 'add_contract.tex', 'app_formal.tex',
    'fig2_three_verdicts.pdf', 'fig5_vehicle.pdf', 'fig7_airframe.jpg',
    'fig4_clearance_timeline.pdf', 'fig8_falsefree.pdf', 'fig9_stop_events.pdf',
    'fig10_braking_cells.pdf', 'fig9_spec_impl.pdf',
]
NEW_SCRIPTS = [
    'exact_geometry.py', 'audit_exact_latency.py', 'run_exact_gate_r33.py',
    'measure_exact_coldstart.py', 'inspect_r33.py', 'make_r33_package.py',
]

README = '''# Round-33 supplementary evidence

This archive supports an empirical failure analysis, not a demonstrated
real-time runtime-assurance mechanism.

## What changed in r33
Round 32 made the geometric object consistent across permit queries, frame
containment, continuous sweeps and stopping sweeps.  Round 33 asks the three
questions that consistency left open: can the exact predicate run in the
control loop, what does it do to the mission, and where does the real-time cost
actually sit.

- `exact_geometry.py` compiles the same analytic segment--AABB predicate with
  numba.  Against `geometry_volume.py`, 20,000 random pairs differ by at most
  1.78e-15 m.
- `audit_exact_latency.py` times the predicate at the operating radii, one
  query and one radius at a time.  Counts reproduce r32 exactly: 3,642 / 27,410
  failing intervals and 5,197 / 27,478 failing stop frames at 0.433 / 0.641 m.
  The old 49.4 / 55.5 ms tails came from a five-radius batch with a 1.633 m
  candidate box, not from the deployed query.  Here p99 is 0.13--0.30 ms.
- `run_exact_gate_r33.py` puts the compiled predicate in the live controller
  (`WM_EXACT_VOLUME=1`).  The visible mission is refused at segment 306 while
  lifting at 0.390 m/s, 24.98 m from the barrier; the 15 s certified stop ends
  with no contact, and horizontal task progress is zero.  The single exact stop
  query costs 0.339 ms; the decision block is 168.6 ms, of which the sensing
  block is 166.0 ms.  Geometry fits the 16.67 ms step; the complete gate does
  not.
- `measure_exact_coldstart.py` measures a fresh numba cache: 1,415 ms before
  the first decision (463 ms import, 952 ms first call).  The in-loop warm-up
  therefore removes a start-up compilation cost, not a steady-state cost.
- Both exact-gate runs are one scene and one seed.  The run is a closed-loop
  refusal, not a demonstration of useful flight.

## Retained r32 results
The archive keeps the exact-volume audits because they remain the paper's
quantitative core: 532 / 954 clear queries denied at 0.433 / 0.641 m, 3,642 /
27,410 failing intervals, 5,197 / 27,478 failing stop sweeps, no pure
interpolation witness, and the 1.4 mm handover reclassified as an
endpoint-evidence failure.

## Layout
- `paper/`: r33 PDF, source, build log, verification JSON and 24 page renders.
- `code/`: controller snapshots, audit scripts and package builders.
- `results/`: raw runs and audit summaries, including `exact_gate_r33/`.
- `evidence_summary.json`: compact values used in the paper.
- `SHA256SUMS_r33.txt`: SHA-256 for every payload entry except the manifest.

## Reproduction boundary
The volume audits are offline replays of recorded maps and trajectories.  The
exact gate has now flown in one visible scene and one seed, and it refuses at
takeoff; no other refusal state was re-flown under the exact predicate.  The
time split is one depth pass in 308 frames.  The fallback reachable set is still
not certified, and the 0.75 m lattice with whole-cell unknown handling remains
part of the refusal cause.
'''

payload = {}
with zipfile.ZipFile(BASE_R32) as old:
    for arc in old.namelist():
        if arc.startswith('paper/') or arc in {
                'README.md', 'SHA256SUMS_r32.txt', 'r32_verification.json',
                'evidence_summary.json'}:
            continue
        payload[arc] = old.read(arc)

verify = json.loads((PAPER / '_verify_r33' / 'verification.json').read_text(encoding='utf-8'))
continuous = json.loads((RESULTS / 'continuous_volume_r32' / 'summary.json').read_text(encoding='utf-8'))
contract = json.loads((RESULTS / 'continuous_volume_r32' / 'contract_volume.json').read_text(encoding='utf-8'))
stop = json.loads((RESULTS / 'continuous_volume_r32' / 'stop_volume.json').read_text(encoding='utf-8'))
conformance = json.loads((RESULTS / 'continuous_volume_r32' / 'geometry_conformance.json').read_text(encoding='utf-8'))
latency = json.loads((RESULTS / 'exact_latency_r33' / 'summary.json').read_text(encoding='utf-8'))
gate = json.loads((RESULTS / 'exact_gate_r33' / 'visible_exact_la04_w15b' / 'summary.json').read_text(encoding='utf-8'))
cold = json.loads((RESULTS / 'exact_coldstart_r33' / 'summary.json').read_text(encoding='utf-8'))

csummary = contract['summary']
cby = csummary['by_verdict']
clear = cby['clear']
blocked = cby['blocked']
undecidable = cby['undecidable']

truthy = lambda ar: [r for r in ar if r]


def interval_band(key):
    return dict(
        median_ms=[min(r[key]['median'] for r in latency['runs']),
                   max(r[key]['median'] for r in latency['runs'])],
        p99_ms=[min(r[key]['p99'] for r in latency['runs']),
                max(r[key]['p99'] for r in latency['runs'])],
        max_ms=max(r[key]['max'] for r in latency['runs']),
    )


stop_window = next(e for e in gate['events'] if e['kind'] == 'certified_stop_window')
refusal = next(e for e in gate['events'] if e['kind'] == 'stop_entered')

evidence = dict(
    schema='r33_evidence_summary_v1',
    positioning='empirical failure analysis; not a demonstrated real-time runtime-assurance method',
    paper=dict(pages=verify['pages'], bytes=verify['bytes'], words=verify['words'],
               abstract_words=verify['abstract_words'], sha256=verify['sha256'],
               checks=verify['checks']),
    frame_volume_containment=dict(
        frames=30636,
        totals={k: v for k, v in continuous['totals'].items() if k != 'unknown_cells'},
        boundary='point-to-closed-AABB at frame samples; not a swept capsule between frames',
    ),
    query_volume_containment=dict(
        totals=dict(queries=csummary['queries'], clear=clear['queries'],
                    blocked=blocked['queries'], undecidable=undecidable['queries']),
        clear=dict(cover_missing=clear['cover_missing'],
                   cover_missing_cells=clear['cover_missing_cells'],
                   cover_occ=clear['cover_occ'],
                   sweep_occ=clear['sweep_occ']),
        denominator=1049,
    ),
    continuous_volume_containment=dict(
        totals={k: v for k, v in continuous['totals'].items() if k != 'unknown_cells'},
        endpoint_witness=continuous['totals'].get('endpoint_witness', 0),
        boundary='capsule-to-closed-AABB over every consecutive permit interval',
    ),
    stop_volume_containment=dict(totals=stop['totals'],
                                 boundary='stop capsule against closed cubes at every permit frame'),
    handover_rates=dict(
        eps0=dict(switch=148 / 1274, other=3494 / 29359),
        eps208=dict(switch=1139 / 1274, other=26271 / 29359),
    ),
    geometry_conformance=conformance,
    exact_latency=dict(
        radii=latency['radii'], totals=latency['totals'],
        interval_r_env=interval_band('r_env'),
        interval_r_env_eps=interval_band('r_env_eps'),
        stop_r_env=interval_band('stop_r_env'),
        stop_r_env_eps=interval_band('stop_r_env_eps'),
        boundary='one query, one operating radius, box sized to that radius',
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
        sensing_parts_ms={k: gate['timing'][k]['p50'] for k in
                          ['sense_capture', 'sense_readback', 'sense_cloud', 'sense_map', 'sense_journal']},
        gate_overruns=gate['timing']['gate_overruns'],
        note='one scene, one seed; refusal at takeoff; no task progress',
    ),
    exact_coldstart=cold,
    real_time_conclusion='operating-radius geometry fits 16.67 ms; the complete sensing-and-decision block does not',
)

payload['README.md'] = README.encode('utf-8')
payload['evidence_summary.json'] = json.dumps(evidence, indent=2, ensure_ascii=False).encode('utf-8')
payload['r33_verification.json'] = json.dumps(verify, indent=2).encode('utf-8')
payload['paper/Physical_AI_20261121_r33.pdf'] = PDF.read_bytes()
for name in PAPER_FILES:
    candidates = [PAPER / name, RESULTS / 'r3_campus_switch' / name]
    path = next((p for p in candidates if p.is_file()), None)
    if path is None:
        raise FileNotFoundError(f'missing paper source: {name}')
    payload[f'paper/source/{name}'] = path.read_bytes()
payload['paper/build.log'] = (PAPER / '_build_r33.log').read_bytes()
payload['paper/verification/verification.json'] = (PAPER / '_verify_r33' / 'verification.json').read_bytes()
for png in sorted((PAPER / '_verify_r33').glob('page_*.png')):
    payload[f'paper/verification/{png.name}'] = png.read_bytes()

for name in NEW_SCRIPTS:
    payload[f'code/{name}'] = (PAPER / name).read_bytes()
payload['code/live_index.py'] = (ROOT / 'live_index.py').read_bytes()

payload['results/exact_latency_r33/summary.json'] = (RESULTS / 'exact_latency_r33' / 'summary.json').read_bytes()
payload['results/exact_coldstart_r33/summary.json'] = (RESULTS / 'exact_coldstart_r33' / 'summary.json').read_bytes()
gate_root = RESULTS / 'exact_gate_r33'
for path in sorted(gate_root.rglob('*')):
    if not path.is_file():
        continue
    arc = path.relative_to(gate_root).as_posix()
    if arc.startswith('visible_exact_la04_w15/'):
        continue
    payload[f'results/exact_gate_r33/{arc}'] = path.read_bytes()

manifest = [f'{hashlib.sha256(data).hexdigest()}  {arc}' for arc, data in payload.items()]
manifest_text = '\n'.join(sorted(manifest, key=lambda x: x.split('  ', 1)[1])) + '\n'

DELIVERY.mkdir(parents=True, exist_ok=True)
with zipfile.ZipFile(ARCHIVE, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
    for arc in sorted(payload):
        z.writestr(arc, payload[arc])
    z.writestr('SHA256SUMS_r33.txt', manifest_text)

digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
(DELIVERY / 'Physical_AI_supplementary_20261121_r33.sha256').write_text(
    f'{digest}  {ARCHIVE.name}\n', encoding='ascii')

with zipfile.ZipFile(ARCHIVE) as z:
    assert z.testzip() is None
    assert 'paper/Physical_AI_20261121_r33.pdf' in z.namelist()
    assert 'SHA256SUMS_r33.txt' in z.namelist()
    internal = z.read('paper/Physical_AI_20261121_r33.pdf')
    assert hashlib.sha256(internal).hexdigest() == hashlib.sha256(PDF.read_bytes()).hexdigest()
    manifest_lines = z.read('SHA256SUMS_r33.txt').decode('ascii').strip().splitlines()
    bad = []
    for line in manifest_lines:
        sha, arc = line.split('  ', 1)
        if hashlib.sha256(z.read(arc)).hexdigest() != sha:
            bad.append(arc)
    files = len(z.namelist())

print(json.dumps({'archive': str(ARCHIVE), 'sha256': digest, 'files': files,
                  'bytes': ARCHIVE.stat().st_size, 'manifest_entries': len(manifest_lines),
                  'manifest_mismatches': bad}, indent=2))
