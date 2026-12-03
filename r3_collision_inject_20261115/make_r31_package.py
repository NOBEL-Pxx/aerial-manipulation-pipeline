"""Build the round-31 supplementary archive.

Round 31 replaces the centre-lattice containment counts with a closed-voxel
volume audit.  The archive starts from the round-30 payload (raw runs and the
earlier scripts are unchanged evidence), removes the r30 paper and top-level
summaries, and adds the r31 PDF, the volume-audit scripts and their summaries.
"""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
RESULTS = ROOT / 'results'
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
BASE_R30 = DELIVERY / 'Physical_AI_supplementary_20261121_r30.zip'
ARCHIVE = DELIVERY / 'Physical_AI_supplementary_20261121_r31.zip'

PAPER_FILES = [
    'main.tex', 'add_identify.tex', 'add_contract.tex', 'app_formal.tex',
    'fig2_three_verdicts.pdf', 'fig5_vehicle.pdf', 'fig7_airframe.jpg',
    'fig4_clearance_timeline.pdf', 'fig8_falsefree.pdf', 'fig9_stop_events.pdf',
    'fig10_braking_cells.pdf', 'fig9_spec_impl.pdf',
]
NEW_SCRIPTS = [
    'audit_voxel_volume.py', 'audit_frame_volume.py', 'audit_handover_volume.py',
    'audit_hold_matched.py', 'audit_hold_response.py',
    'audit_fallback_containment.py', 'inspect_r31.py', 'make_r31_package.py',
]
NEW_RESULTS = [
    ('voxel_volume_r31', ['summary.json']),
    ('volumetric_semantics_r31', ['summary.json', 'handover_3881.json']),
    ('hold_response_r30', ['summary.json', 'matched_nohold.json']),
]

README = '''# Round-31 supplementary evidence

This archive supports an empirical failure analysis, not a demonstrated
real-time runtime-assurance mechanism.

## What changed in r31
Round 30 repaired a coordinate-representation mismatch and reported 4/4
executed fallbacks contained at the base body radius. That number was still a
centre-lattice result. A cell label is a closed 0.75 m cube, not its centre:
with a 0.433 m body radius, a cube whose centre lies outside the ball can still
intersect it.

Three independent checks are included:

- `audit_voxel_volume.py` gives exact segment-to-AABB distances for every
  executed fallback interval. At eps=0 three of four online runs pass; two of
  four pre-contact fixtures pass. At eps=0.208, online is still 3/4 and the
  fixtures are 0/4. No run or fixture intersects an occupied cube.
- `audit_frame_volume.py` applies the same point-to-closed-AABB test to all
  30,636 permit frames. At eps=0, 3,595 frames at 194 certificates fail; at
  eps=0.208, 27,411 at 1,145; at eps=1.200, 29,317 at 1,224, with 66 frames
  also putting an occupied cube in the ball.
- `audit_handover_volume.py` resolves the former "1.4 mm" handover. The cell
  centre is 0.4331148 m from the body centre, but the body centre lies inside
  the unknown cube, 73.668 mm from its nearest face; the segment-to-box
  distance is zero.

`audit_hold_matched.py` adds a speed-matched no-hold baseline: hold drop
median 21.2 mm/s against 4.1 mm/s, incremental 17.7 mm/s in 450/450 steps.
It is an observational match, not a no-hold replay, and does not demonstrate a
full 15 s certified stop.

## Layout
- `paper/`: r31 PDF, source, build log, page renders and verification.
- `code/`: controller snapshots, audit scripts and package builders.
- `results/`: raw runs plus each audit's summary JSON.
- `evidence_summary.json`: compact values used in the paper.
- `SHA256SUMS_r31.txt`: SHA-256 for every payload entry except the manifest.

## Reproduction boundary
All containment audits are offline replays of recorded maps and trajectories.
`audit_frame_volume.py` tests the body centre against closed cubes at frame
samples, not a swept capsule between frames. `audit_voxel_volume.py` does test
segment-to-box distance for the executed fallback intervals. Neither proves a
whole-set CertifiedStop. The seven-speed bootstrap holds one anchor under four
map snapshots and does not enumerate sensing poses. The hold baseline is a
matched observational comparison. Reference writes, physics returns and
actuator response are separate timing events.
'''

payload = {}
with zipfile.ZipFile(BASE_R30) as old:
    for arc in old.namelist():
        if arc.startswith('paper/') or arc in {
                'README.md', 'SHA256SUMS_r30.txt', 'r30_verification.json',
                'evidence_summary.json', 'excluded_runs.json'}:
            continue
        payload[arc] = old.read(arc)

verify = json.loads((PAPER / '_verify_r31' / 'verification.json').read_text(encoding='utf-8'))
volume = json.loads((RESULTS / 'voxel_volume_r31' / 'summary.json').read_text(encoding='utf-8'))
frames = json.loads((RESULTS / 'volumetric_semantics_r31' / 'summary.json').read_text(encoding='utf-8'))
handover = json.loads((RESULTS / 'volumetric_semantics_r31' / 'handover_3881.json').read_text(encoding='utf-8'))
hold = json.loads((RESULTS / 'hold_response_r30' / 'summary.json').read_text(encoding='utf-8'))
matched = json.loads((RESULTS / 'hold_response_r30' / 'matched_nohold.json').read_text(encoding='utf-8'))
sweep = json.loads((RESULTS / 'bootstrap_sweep_r30' / 'summary.json').read_text(encoding='utf-8'))
tubes = json.loads((RESULTS / 'stop_tube_r29' / 'summary.json').read_text(encoding='utf-8'))
schedule = json.loads((RESULTS / 'certificate_schedule_r29' / 'summary.json').read_text(encoding='utf-8'))

online = [r for r in volume['runs'] if 'eps0' in r and r['case'].startswith('visible')]
fixtures = [r for r in volume['runs'] if 'eps0' in r and r['case'].startswith('a33')]
frame_totals = {
    key: {
        'failing_frames': sum(r[key]['failing_frames'] for r in frames['runs']),
        'affected_certificates': sum(r[key]['affected_certificates'] for r in frames['runs']),
        'occupied_frames': sum(r[key]['occupied_frames'] for r in frames['runs']),
    }
    for key in ['eps0', 'eps015', 'eps208', 'eps400', 'eps1200']
}
hold_small = {k: v for k, v in hold.items() if k != 'rows'}

evidence = dict(
    schema='r31_evidence_summary_v2',
    positioning='empirical failure analysis; not a demonstrated real-time runtime-assurance method',
    paper=dict(pages=verify['pages'], bytes=verify['bytes'], words=verify['words'],
               abstract_words=verify['abstract_words'], checks=verify['checks']),
    semantics=dict(
        grid_m=volume['grid_m'], body_radius_m=volume['body_radius_m'],
        definition=volume['geometry'],
        centre_lattice_prior='r30 4/4 online and 4/4 fixtures; the 4/4 was a centre predicate',
    ),
    voxel_volume_containment=dict(
        eps0=dict(online_passed=sum(1 for r in online if r['eps0']['containment_pass']),
                  online_total=len(online),
                  fixture_passed=sum(1 for r in fixtures if r['eps0']['containment_pass']),
                  fixture_total=len(fixtures),
                  runs=volume['runs']),
        eps208=dict(online_passed=sum(1 for r in online if r['eps208']['containment_pass']),
                    online_total=len(online),
                    fixture_passed=sum(1 for r in fixtures if r['eps208']['containment_pass']),
                    fixture_total=len(fixtures)),
        controls=volume['controls'],
    ),
    frame_volume_containment=dict(
        frames=30636, totals=frame_totals,
        per_run={r['case']: {k: r[k] for k in ['eps0', 'eps015', 'eps208', 'eps400', 'eps1200']}
                 for r in frames['runs']},
        boundary='point-to-closed-AABB at frame samples; not a swept capsule between frames',
    ),
    handover=handover,
    protective_hold=dict(
        one_step=hold_small,
        matched_nohold=dict(
            n=matched['n'],
            hold_drop_p50=matched['hold_drop_p50_m_s'],
            nohold_drop_p50=matched['nohold_drop_p50_m_s'],
            diff_p50=matched['hold_minus_nohold_p50_m_s'],
            diff_min=matched['hold_minus_nohold_min_m_s'],
            diff_max=matched['hold_minus_nohold_max_m_s'],
            hold_more_negative_fraction=matched['hold_more_negative_fraction'],
            match_speed_error_max=matched['speed_match_abs_max_m_s'],
            caveat='observational speed match; not a no-hold replay and not a 15 s stop',
        ),
    ),
    strict_bootstrap=dict(
        protocol=sweep['protocol'], limitation=sweep['limitation'],
        all_unknown=all(q['verdict'] == 'unknown'
                        for r in sweep['rounds'] for q in r['queries'].values()),
        speed_counts={f'{s:g}': sweep['rounds'][0]['queries'][f'{s:.2f}']['unknown_cells']
                      for s in sweep['speeds_m_s']},
    ),
    handover_schedule=dict(totals=schedule['totals'], rule=schedule['rule'],
                           successor_rule=schedule['successor_rule']),
    free_space=tubes['free_space'], wall_contact_sliding=tubes['wall_contact_sliding'],
    real_time=dict(index_max_ms=4.1527, query_max_ms=0.6251,
                   decision_max_ms=649.5234, decisions=823,
                   reference_write_max_ms=7.35, reference_write_overruns=0,
                   physics_return_max_ms=19.981, physics_return_overruns=23,
                   conclusion='reference write meets the period in 450/450; held physics return misses in 23/450'),
)
payload['README.md'] = README.encode('utf-8')
payload['evidence_summary.json'] = json.dumps(evidence, indent=2).encode('utf-8')
payload['r31_verification.json'] = json.dumps(verify, indent=2).encode('utf-8')

payload[f'paper/Physical_AI_20261121_r31.pdf'] = (PAPER / 'main.pdf').read_bytes()
for name in PAPER_FILES:
    candidates = [PAPER / name, RESULTS / 'r3_campus_switch' / name]
    path = next((p for p in candidates if p.is_file()), None)
    if path is None:
        raise FileNotFoundError(f'missing paper source: {name}')
    payload[f'paper/source/{name}'] = path.read_bytes()
payload['paper/build.log'] = (PAPER / '_build_r31.log').read_bytes()
payload['paper/verification/verification.json'] = (PAPER / '_verify_r31' / 'verification.json').read_bytes()
for png in sorted((PAPER / '_verify_r31').glob('page_*.png')):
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
    z.writestr('SHA256SUMS_r31.txt', manifest_text)

digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
(DELIVERY / 'Physical_AI_supplementary_20261121_r31.sha256').write_text(
    f'{digest}  {ARCHIVE.name}\n', encoding='ascii')

with zipfile.ZipFile(ARCHIVE) as z:
    assert z.testzip() is None
    assert 'paper/Physical_AI_20261121_r31.pdf' in z.namelist()
    assert 'SHA256SUMS_r31.txt' in z.namelist()
    internal = z.read('paper/Physical_AI_20261121_r31.pdf')
    assert hashlib.sha256(internal).hexdigest() == hashlib.sha256((PAPER / 'main.pdf').read_bytes()).hexdigest()
    manifest_lines = z.read('SHA256SUMS_r31.txt').decode('ascii').strip().splitlines()
    bad = []
    for line in manifest_lines:
        sha, arc = line.split('  ', 1)
        if hashlib.sha256(z.read(arc)).hexdigest() != sha:
            bad.append(arc)
    files = len(z.namelist())

print(json.dumps({'archive': str(ARCHIVE), 'sha256': digest, 'files': files,
                  'bytes': ARCHIVE.stat().st_size, 'manifest_entries': len(manifest_lines),
                  'manifest_mismatches': bad}, indent=2))
