"""Build the round-30 supplementary archive from corrected evidence.

The round-29 archive is not reusable as-is: it contains the pre-correction
fallback audit and a PDF whose 4/4 containment claim was withdrawn. This
builder starts from the round-28 shared payload, replaces the paper and audit
scripts, and adds the corrected summaries for executed containment,
localization, the strict bootstrap speed sweep and the one-step hold response.
"""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
RESULTS = ROOT / 'results'
R29 = RESULTS / 'r29_20261121'
PRE = RESULTS / 'state_refly_20261121'
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
ARCHIVE = DELIVERY / 'Physical_AI_supplementary_20261121_r30.zip'
BASE_R28 = DELIVERY / 'Physical_AI_supplementary_20261121_r28.zip'

VALID = ['strict_bootstrap_safe_scan', 'visible_occupied_safe_scan',
         'visible_occupied_safe_scan_legacy',
         'free_low_f600', 'free_low_f800', 'free_low_f1000']
PRE_NAMES = ['a3300_gap092', 'a3340_gap060', 'a3360_gap044', 'a3380_gap028']
SCRIPTS = ['run_r29.py', 'readback_r29.py', 'audit_certificate_schedule.py',
           'audit_fallback_containment.py', 'audit_fallback_localization.py',
           'audit_bootstrap_sweep.py', 'audit_hold_response.py',
           'audit_stop_decomposition.py', 'audit_handover.py',
           'audit_supercover_gap.py', 'verify_r29.py', 'inspect_r30.py',
           'make_r30_package.py']
PAPER_FILES = ['main.tex', 'add_identify.tex', 'add_contract.tex', 'app_formal.tex',
               'fig2_three_verdicts.pdf', 'fig5_vehicle.pdf', 'fig7_airframe.jpg',
               'fig4_clearance_timeline.pdf', 'fig8_falsefree.pdf',
               'fig9_stop_events.pdf', 'fig10_braking_cells.pdf', 'fig9_spec_impl.pdf']
NEW_FOLDERS = ['fallback_containment_r29', 'fallback_localization_r30',
               'bootstrap_sweep_r30', 'hold_response_r30',
               'certificate_schedule_r29', 'stop_tube_r29']

README = '''# Round-30 supplementary evidence

This archive supports an empirical failure analysis, not a claim of a complete
real-time runtime-assurance mechanism.

## Correction carried by r30
The round-29 implementation of `audit_fallback_containment.py` compared
cell-centre coordinates returned by `tube()` with integer lattice keys built by
the map loader. The intersection was empty by construction. There was also a
snapshot-prefix error: the audit admitted map deltas committed after the query
sequence. Both are fixed here.

Corrected result: at the base body radius all 4 executed fallback trajectories
are contained in the refusal-time known-free map (3,596/3,596 intervals). At
the expanded 0.208 m tracking tube, 3 of 4 pass; one strict takeoff refusal has
one persistent boundary cell at (0, 0, 7.5) m, 0.4497 m below the anchor and
0.4449 m from the executed path, present in all 899 intervals. Executed
containment does not imply a whole-set CertifiedStop.

## Layout
- `paper/`: r30 PDF, source, build log, page renders and verification.
- `code/`: controller snapshots and all launcher/audit/verification scripts.
- `results/r29_20261121/`: raw r29 runs retained unchanged.
- `results/state_refly_20261121/`: four pre-contact fallback fixtures.
- `results/fallback_containment_r29/`: corrected executed-fallback audit.
- `results/fallback_localization_r30/`: unique/persistent uncovered cells.
- `results/bootstrap_sweep_r30/`: seven-speed strict bootstrap replay.
- `results/hold_response_r30/`: one-step physical response to the hold reference.
- `results/certificate_schedule_r29/`: frame-boundary handover audit.
- `results/stop_tube_r29/`: free-space and wall-contact stopping envelopes.
- `evidence_summary.json`: compact values used in the paper.
- `SHA256SUMS_r30.txt`: SHA-256 for every payload entry except the manifest.

## Reproduction boundary
The audits above are offline replays of recorded maps and trajectories. The
450-scan hold measurement is one 60 Hz physics step; it is not a stopping
distance or a CertifiedStop. The seven-speed bootstrap sweep holds the body at
one anchor under four rounds of eight headings and does not enumerate all
sensing poses. The three free-space and eight wall-contact points are
single-seed empirical envelopes, not robust reachable sets. Reference writes,
physics-step returns and real actuator response are separate timing events.
'''

EXCLUSIONS = {
    'strict_bootstrap_invalid_nameerror': 'implementation NameError; no physical conclusion',
    'strict_bootstrap_invalid_key': 'implementation KeyError; no physical conclusion',
    'strict_bootstrap_invalid_evidence_schema': 'duplicate evidence keyword; no physical conclusion',
    'visible_occupied_safe_scan_pilot': 'superseded pilot; not used for final timing',
    'visible_occupied_safe_scan_long_600_timeout': 'timeout before refusal; no completed long run',
    'free_low_f600_premature_map_refusal': 'map gate refused during takeoff; not a free-space calibration',
    'free_low_f800_premature_map_refusal': 'map gate refused during takeoff; not a free-space calibration',
    'free_low_f1000_premature_map_refusal': 'map gate refused during takeoff; not a free-space calibration',
    'free_low_f600_prospective_off_truthy': 'non-empty off string enabled strict checking',
    'free_low_f800_prospective_off_truthy': 'non-empty off string enabled strict checking',
    'free_low_f1000_prospective_off_truthy': 'non-empty off string enabled strict checking',
    'free_low_f600_map_gate_still_enabled': 'map gate remained enabled; invalid calibration',
    'free_low_f800_map_gate_still_enabled': 'map gate remained enabled; invalid calibration',
    'free_low_f1000_map_gate_still_enabled': 'map gate remained enabled; invalid calibration',
    'free_low_f600_trigger_inside_disabled_gate': 'trigger scoped inside disabled branch',
    'free_low_f600_unguarded_speed_confound': 'disabling GUARDED changed reference-speed semantics',
    'free_low_f800_unguarded_speed_confound': 'disabling GUARDED changed reference-speed semantics',
    'free_low_f1000_unguarded_speed_confound': 'disabling GUARDED changed reference-speed semantics',
}


def main():
    for name in VALID:
        if not (R29 / name / 'summary.json').is_file():
            raise RuntimeError(f'missing final run: {name}')
    verify = json.loads((PAPER / '_verify_r30' / 'verification.json').read_text(encoding='utf-8'))
    fallback = json.loads((RESULTS / 'fallback_containment_r29' / 'summary.json').read_text(encoding='utf-8'))
    loc = json.loads((RESULTS / 'fallback_localization_r30' / 'summary.json').read_text(encoding='utf-8'))
    sweep = json.loads((RESULTS / 'bootstrap_sweep_r30' / 'summary.json').read_text(encoding='utf-8'))
    hold = json.loads((RESULTS / 'hold_response_r30' / 'summary.json').read_text(encoding='utf-8'))
    schedule = json.loads((RESULTS / 'certificate_schedule_r29' / 'summary.json').read_text(encoding='utf-8'))
    tubes = json.loads((RESULTS / 'stop_tube_r29' / 'summary.json').read_text(encoding='utf-8'))
    fallback_runs = [{k: v for k, v in r.items() if k != 'events'} for r in fallback['runs']]
    hold_small = {k: v for k, v in hold.items() if k != 'rows'}
    evidence = dict(
        schema='r30_evidence_summary_v1',
        positioning='empirical failure analysis; not a demonstrated real-time runtime-assurance method',
        paper=dict(pages=verify['pages'], bytes=verify['bytes'], words=verify['words'],
                   abstract_words=verify['abstract_words'], checks=verify['checks']),
        audit_correction=dict(
            bug='cell-centre metre coordinates compared with integer lattice keys; query snapshot included later deltas',
            corrected='base body radius 4/4 contained; expanded 0.208 m tube 3/4; one persistent boundary cell',
            old_claim_withdrawn='4/4 executed containment failures'),
        executed_fallback=fallback_runs,
        fallback_localization=loc['runs'],
        strict_bootstrap_sweep=dict(
            protocol=sweep['protocol'],
            limitation=sweep['limitation'],
            speed_counts={f'{s:g}': sweep['rounds'][0]['queries'][f'{s:.2f}']['unknown_cells']
                          for s in sweep['speeds_m_s']},
            all_unknown=all(r['queries'][f'{s:.2f}']['verdict'] == 'unknown'
                            for r in sweep['rounds'] for s in sweep['speeds_m_s']),
        ),
        protective_hold=hold_small,
        handover=dict(totals=schedule['totals'], rule=schedule['rule'],
                      successor_rule=schedule['successor_rule']),
        free_space=tubes['free_space'],
        wall_contact_sliding=tubes['wall_contact_sliding'],
        real_time=dict(index_max_ms=4.1527, query_max_ms=0.6251,
                       decision_max_ms=649.5234, decisions=823,
                       reference_write_max_ms=7.349, reference_write_overruns=0,
                       physics_return_max_ms=19.981, physics_return_overruns=23,
                       conclusion='reference write meets the period in 450/450; held physics return misses in 23/450'),
        excluded_runs=EXCLUSIONS,
    )

    entries = []

    def add(path, arc):
        if not path.is_file():
            raise FileNotFoundError(path)
        entries.append((path, arc))

    add(PAPER / 'main.pdf', 'paper/Physical_AI_20261121_r30.pdf')
    for name in PAPER_FILES:
        candidates = [PAPER / name, RESULTS / 'r3_campus_switch' / name]
        path = next((p for p in candidates if p.is_file()), None)
        if path is None:
            raise FileNotFoundError(f'missing paper source: {name}')
        add(path, f'paper/source/{name}')
    verify_dir = PAPER / '_verify_r30'
    if verify_dir.is_dir():
        for path in sorted(verify_dir.iterdir()):
            if path.is_file():
                add(path, f'paper/verification/{path.name}')
    for name in ['campus_inspection.py', 'teleop_m1.py', 'live_index.py']:
        add(ROOT / name, f'code/{name}')
    for name in SCRIPTS:
        add(PAPER / name, f'code/{name}')
    for name in VALID:
        for path in sorted((R29 / name).iterdir()):
            if path.is_file():
                add(path, f'results/r29_20261121/{name}/{path.name}')
    for name in ['PREREG.json', 'readback.json']:
        add(R29 / name, f'results/r29_20261121/{name}')
    for name in PRE_NAMES:
        for path in sorted((PRE / name).iterdir()):
            if path.is_file():
                add(path, f'results/state_refly_20261121/{name}/{path.name}')
    for folder in NEW_FOLDERS:
        for path in sorted((RESULTS / folder).iterdir()):
            if path.is_file():
                add(path, f'results/{folder}/{path.name}')

    payload = {}
    if BASE_R28.is_file():
        with zipfile.ZipFile(BASE_R28) as old:
            for arc in old.namelist():
                if arc.startswith('paper/') or arc in {
                        'README.md', 'SHA256SUMS_r28.txt', 'r28_verification.json'}:
                    continue
                payload[arc] = old.read(arc)
    for path, arc in entries:
        payload[arc] = path.read_bytes()
    texts = {
        'README.md': README,
        'evidence_summary.json': json.dumps(evidence, indent=2),
        'excluded_runs.json': json.dumps(EXCLUSIONS, indent=2),
        'r30_verification.json': json.dumps(verify, indent=2),
    }
    for arc, content in texts.items():
        payload[arc] = content.encode('utf-8')

    manifest = [f'{hashlib.sha256(data).hexdigest()}  {arc}' for arc, data in payload.items()]
    manifest_text = '\n'.join(sorted(manifest, key=lambda x: x.split('  ', 1)[1])) + '\n'

    DELIVERY.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(ARCHIVE, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for arc in sorted(payload):
            z.writestr(arc, payload[arc])
        z.writestr('SHA256SUMS_r30.txt', manifest_text)
    digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
    (DELIVERY / 'Physical_AI_supplementary_20261121_r30.sha256').write_text(
        f'{digest}  {ARCHIVE.name}\n', encoding='ascii')
    with zipfile.ZipFile(ARCHIVE) as z:
        assert z.testzip() is None
        assert 'paper/Physical_AI_20261121_r30.pdf' in z.namelist()
        assert 'SHA256SUMS_r30.txt' in z.namelist()
        assert 'evidence_summary.json' in z.namelist()
        files = len(z.namelist())
    print(json.dumps({'archive': str(ARCHIVE), 'sha256': digest, 'files': files,
                      'bytes': ARCHIVE.stat().st_size}, indent=2))


if __name__ == '__main__':
    main()
