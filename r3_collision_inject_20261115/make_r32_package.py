"""Build the round-32 supplementary archive.

Round 32 propagates the exact voxel-volume predicate through the whole
evidence chain: every inter-frame interval, every permit query, every stop
sweep, and a standalone geometry-conformance suite.  The archive starts from
the round-31 payload (raw runs and earlier scripts unchanged evidence), removes
the r31 paper and top-level summaries, and adds the r32 PDF, the new scripts
and their summaries.
"""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
RESULTS = ROOT / 'results'
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
BASE_R31 = DELIVERY / 'Physical_AI_supplementary_20261121_r31.zip'
ARCHIVE = DELIVERY / 'Physical_AI_supplementary_20261121_r32.zip'

PAPER_FILES = [
    'main.tex', 'add_identify.tex', 'add_contract.tex', 'app_formal.tex',
    'fig2_three_verdicts.pdf', 'fig5_vehicle.pdf', 'fig7_airframe.jpg',
    'fig4_clearance_timeline.pdf', 'fig8_falsefree.pdf', 'fig9_stop_events.pdf',
    'fig10_braking_cells.pdf', 'fig9_spec_impl.pdf',
]
NEW_SCRIPTS = [
    'geometry_volume.py', '_test_geometry.py', 'geometry_conformance.py',
    'audit_continuous_volume.py', 'audit_contract_volume.py',
    'audit_stop_volume.py', 'inspect_r32.py', 'make_r32_package.py',
]
NEW_RESULTS = [
    ('continuous_volume_r32', ['summary.json', 'contract_volume.json',
                               'stop_volume.json', 'geometry_conformance.json']),
]

README = '''# Round-32 supplementary evidence

This archive supports an empirical failure analysis, not a demonstrated
real-time runtime-assurance mechanism.

## What changed in r32
Round 31 replaced the centre-lattice test with an exact closed-voxel
intersection test, but propagated that correction only through frame samples
and one highlighted handover. Round 32 applies the same predicate to every
inter-frame interval, every permit query and every stop sweep, and adds a
standalone conformance suite for the geometric predicate.

- `audit_continuous_volume.py` tests the swept capsule over all 30,633
  permit-carrying intervals. At eps=0, 3,642 intervals fail at 148
  certificates; at eps=0.208, 27,410 fail at 1,139 handovers. No interval was
  found in which both endpoint balls are contained while the capsule fails.
- `audit_contract_volume.py` re-runs the 1,049 clear permit queries. The exact
  predicate denies 532 at eps=0, 605 at 15 mm, 954 at 0.208 m, 973 at 0.400 m
  and 1,008 at 1.200 m; the old centre predicate gave 0, 5, 37, 244 and 920.
- `audit_stop_volume.py` re-runs all 30,636 stop sweeps. The stop sweep lacks
  known-free coverage on 5,197 frames at the body radius and 27,478 at
  0.208 m; against the body clause it adds 1,602 and 67 frames, not the centre
  arithmetic's 1,070 and 127.
- `geometry_conformance.py` fixes the predicate with analytic face, edge,
  corner, inside, zero-length, parallel-face, endpoint-penetration and
  long-segment cases; closed contact at d=r fails while d=r+1e-6 does not;
  1,000 random pairs agree with an independent ternary search to 3.6e-15 m;
  and 48 axis permutations and sign flips change no distance.

The 1.4 mm handover is retained as an endpoint-evidence failure, not as a pure
interpolation witness: certificate 148 does not contain either endpoint ball,
both endpoint centres lie inside the unknown cube, and no endpoint-pass /
segment-fail interval exists on this record.

## Layout
- `paper/`: r32 PDF, source, build log, page renders and verification.
- `code/`: controller snapshots, audit scripts and package builders.
- `results/`: raw runs plus each audit's summary JSON.
- `evidence_summary.json`: compact values used in the paper.
- `SHA256SUMS_r32.txt`: SHA-256 for every payload entry except the manifest.

## Reproduction boundary
All containment audits are offline replays of recorded maps and trajectories.
The closed-cube predicate has not been run inside the 60 Hz controller; its
timing is an offline geometry cost. The fallback audit covers the flown member
only, not the disturbed reachable set. The protective-hold comparison remains
a speed-matched observational baseline, not a same-state do(Hold=1) branch.
'''

payload = {}
with zipfile.ZipFile(BASE_R31) as old:
    for arc in old.namelist():
        if arc.startswith('paper/') or arc in {
                'README.md', 'SHA256SUMS_r31.txt', 'r31_verification.json',
                'evidence_summary.json'}:
            continue
        payload[arc] = old.read(arc)

verify = json.loads((PAPER / '_verify_r32' / 'verification.json').read_text(encoding='utf-8'))
continuous = json.loads((RESULTS / 'continuous_volume_r32' / 'summary.json').read_text(encoding='utf-8'))
contract = json.loads((RESULTS / 'continuous_volume_r32' / 'contract_volume.json').read_text(encoding='utf-8'))
stop = json.loads((RESULTS / 'continuous_volume_r32' / 'stop_volume.json').read_text(encoding='utf-8'))
conformance = json.loads((RESULTS / 'continuous_volume_r32' / 'geometry_conformance.json').read_text(encoding='utf-8'))
frames = json.loads((RESULTS / 'volumetric_semantics_r31' / 'summary.json').read_text(encoding='utf-8'))
volume = json.loads((RESULTS / 'voxel_volume_r31' / 'summary.json').read_text(encoding='utf-8'))
handover = json.loads((RESULTS / 'volumetric_semantics_r31' / 'handover_3881.json').read_text(encoding='utf-8'))
hold = json.loads((RESULTS / 'hold_response_r30' / 'summary.json').read_text(encoding='utf-8'))
matched = json.loads((RESULTS / 'hold_response_r30' / 'matched_nohold.json').read_text(encoding='utf-8'))

frame_totals = {
    key: {
        'failing_frames': sum(r[key]['failing_frames'] for r in frames['runs']),
        'affected_certificates': sum(r[key]['affected_certificates'] for r in frames['runs']),
        'occupied_frames': sum(r[key]['occupied_frames'] for r in frames['runs']),
    }
    for key in ['eps0', 'eps015', 'eps208', 'eps400', 'eps1200']
}
online = [r for r in volume['runs'] if 'eps0' in r and r['case'].startswith('visible')]
fixtures = [r for r in volume['runs'] if 'eps0' in r and r['case'].startswith('a33')]

continuous_totals = {k: v for k, v in continuous['totals'].items()
                     if k != 'unknown_cells'}
csummary = contract['summary']
cby = csummary['by_verdict']
contract_clear = cby['clear']
contract_blocked = cby['blocked']
contract_undecidable = cby['undecidable']
stop_totals = stop['totals']

evidence = dict(
    schema='r32_evidence_summary_v1',
    positioning='empirical failure analysis; not a demonstrated real-time runtime-assurance method',
    paper=dict(pages=verify['pages'], bytes=verify['bytes'], words=verify['words'],
               abstract_words=verify['abstract_words'], checks=verify['checks']),
    semantics=dict(
        grid_m=volume['grid_m'], body_radius_m=volume['body_radius_m'],
        epsilon_tracking_m=0.208, definition=volume['geometry'],
        previous_centre_counts='frame 0/943 and query 0/5/37/244/920',
    ),
    frame_volume_containment=dict(
        frames=30636, totals=frame_totals,
        boundary='point-to-closed-AABB at frame samples; not a swept capsule between frames',
    ),
    continuous_volume_containment=dict(
        totals=continuous_totals,
        per_run={r['case']: {k: r[k] for k in ['eps0', 'eps208']}
                 for r in continuous['runs']},
        boundary='capsule-to-closed-AABB over every consecutive permit interval',
        endpoint_witness=continuous['totals'].get('endpoint_witness', 0),
    ),
    query_volume_containment=dict(
        totals=dict(queries=csummary['queries'], clear=contract_clear['queries'],
                    blocked=contract_blocked['queries'],
                    undecidable=contract_undecidable['queries']),
        clear=dict(cover_missing=contract_clear['cover_missing'],
                   cover_missing_cells=contract_clear['cover_missing_cells'],
                   cover_occ=contract_clear['cover_occ'],
                   sweep_occ=contract_clear['sweep_occ']),
        blocked=dict(cover_missing=contract_blocked['cover_missing'],
                     cover_occ=contract_blocked['cover_occ'],
                     sweep_occ=contract_blocked['sweep_occ']),
        denominator=1049,
    ),
    stop_volume_containment=dict(totals=stop_totals,
                                 boundary='stop capsule against closed cubes at every permit frame'),
    geometry_conformance=conformance,
    fallback_volume=dict(
        eps0=dict(online_passed=sum(1 for r in online if r['eps0']['containment_pass']),
                  online_total=len(online),
                  fixture_passed=sum(1 for r in fixtures if r['eps0']['containment_pass']),
                  fixture_total=len(fixtures)),
        eps208=dict(online_passed=sum(1 for r in online if r['eps208']['containment_pass']),
                    online_total=len(online),
                    fixture_passed=sum(1 for r in fixtures if r['eps208']['containment_pass']),
                    fixture_total=len(fixtures)),
        controls=volume['controls'],
    ),
    handover=handover,
    protective_hold=dict(
        one_step={k: v for k, v in hold.items() if k != 'rows'},
        matched_nohold=dict(
            n=matched['n'], hold_drop_p50=matched['hold_drop_p50_m_s'],
            nohold_drop_p50=matched['nohold_drop_p50_m_s'],
            diff_p50=matched['hold_minus_nohold_p50_m_s'],
            diff_min=matched['hold_minus_nohold_min_m_s'],
            diff_max=matched['hold_minus_nohold_max_m_s'],
            hold_more_negative_fraction=matched['hold_more_negative_fraction'],
            match_speed_error_max=matched['speed_match_abs_max_m_s'],
            caveat='observational speed match; not a no-hold replay and not a 15 s stop',
        ),
    ),
    real_time=dict(
        exact_interval_ms={r['case']: {k: r[k] for k in
                                       ['median_ms', 'p95_ms', 'p99_ms', 'max_ms']}
                           for r in continuous['runs']},
        exact_stop_ms={r['case']: r['geometry_ms'] for r in stop['runs']},
        old_index_max_ms=4.1527, old_query_max_ms=0.6251,
        old_decision_max_ms=649.5234, old_decisions=823,
        inflation_trigger_rate=dict(
            intervals=round(27410 / 30633, 4),
            stop_frames=round(27478 / 30636, 4)),
        conclusion='offline geometry only; the exact predicate has not run in the 60 Hz loop',
    ),
)
payload['README.md'] = README.encode('utf-8')
payload['evidence_summary.json'] = json.dumps(evidence, indent=2).encode('utf-8')
payload['r32_verification.json'] = json.dumps(verify, indent=2).encode('utf-8')

payload['paper/Physical_AI_20261121_r32.pdf'] = (PAPER / 'main.pdf').read_bytes()
for name in PAPER_FILES:
    candidates = [PAPER / name, RESULTS / 'r3_campus_switch' / name]
    path = next((p for p in candidates if p.is_file()), None)
    if path is None:
        raise FileNotFoundError(f'missing paper source: {name}')
    payload[f'paper/source/{name}'] = path.read_bytes()
payload['paper/build.log'] = (PAPER / '_build_r32.log').read_bytes()
payload['paper/verification/verification.json'] = (PAPER / '_verify_r32' / 'verification.json').read_bytes()
for png in sorted((PAPER / '_verify_r32').glob('page_*.png')):
    payload[f'paper/verification/{png.name}'] = png.read_bytes()

for name in NEW_SCRIPTS:
    payload[f'code/{name}'] = (PAPER / name).read_bytes()
for folder, names in NEW_RESULTS:
    for name in names:
        payload[f'results/{folder}/{name}'] = (RESULTS / folder / name).read_bytes()

manifest = [f'{hashlib.sha256(data).hexdigest()}  {arc}' for arc, data in payload.items()]
manifest_text = '\n'.join(sorted(manifest, key=lambda x: x.split('  ', 1)[1])) + '\n'

DELIVERY.mkdir(parents=True, exist_ok=True)
with zipfile.ZipFile(ARCHIVE, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
    for arc in sorted(payload):
        z.writestr(arc, payload[arc])
    z.writestr('SHA256SUMS_r32.txt', manifest_text)

digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
(DELIVERY / 'Physical_AI_supplementary_20261121_r32.sha256').write_text(
    f'{digest}  {ARCHIVE.name}\n', encoding='ascii')

with zipfile.ZipFile(ARCHIVE) as z:
    assert z.testzip() is None
    assert 'paper/Physical_AI_20261121_r32.pdf' in z.namelist()
    assert 'SHA256SUMS_r32.txt' in z.namelist()
    internal = z.read('paper/Physical_AI_20261121_r32.pdf')
    assert hashlib.sha256(internal).hexdigest() == hashlib.sha256((PAPER / 'main.pdf').read_bytes()).hexdigest()
    manifest_lines = z.read('SHA256SUMS_r32.txt').decode('ascii').strip().splitlines()
    bad = []
    for line in manifest_lines:
        sha, arc = line.split('  ', 1)
        if hashlib.sha256(z.read(arc)).hexdigest() != sha:
            bad.append(arc)
    files = len(z.namelist())

print(json.dumps({'archive': str(ARCHIVE), 'sha256': digest, 'files': files,
                  'bytes': ARCHIVE.stat().st_size, 'manifest_entries': len(manifest_lines),
                  'manifest_mismatches': bad}, indent=2))
