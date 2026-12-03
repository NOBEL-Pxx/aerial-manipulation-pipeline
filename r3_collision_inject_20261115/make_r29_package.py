"""Build the round-29 supplementary archive from final, explicitly named evidence."""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
RESULTS = ROOT / 'results'
R29 = RESULTS / 'r29_20261121'
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
ARCHIVE = DELIVERY / 'Physical_AI_supplementary_20261121_r29.zip'
BASE_R28 = DELIVERY / 'Physical_AI_supplementary_20261121_r28.zip'
VALID = ['strict_bootstrap_safe_scan', 'visible_occupied_safe_scan',
         'visible_occupied_safe_scan_legacy',
         'free_low_f600', 'free_low_f800', 'free_low_f1000']
SCRIPTS = ['run_r29.py', 'readback_r29.py', 'audit_certificate_schedule.py',
           'audit_fallback_containment.py', 'audit_stop_decomposition.py',
           'audit_handover.py', 'audit_supercover_gap.py', 'verify_r29.py',
           'make_r29_package.py']
PAPER_FILES = ['main.tex', 'add_identify.tex', 'add_contract.tex', 'app_formal.tex',
               'fig2_three_verdicts.pdf', 'fig5_vehicle.pdf', 'fig7_airframe.jpg',
               'fig4_clearance_timeline.pdf', 'fig8_falsefree.pdf',
               'fig9_stop_events.pdf', 'fig10_braking_cells.pdf', 'fig9_spec_impl.pdf']
EXCLUSIONS = {
    'strict_bootstrap_invalid_nameerror': 'implementation NameError; no physical conclusion',
    'strict_bootstrap_invalid_key': 'implementation KeyError; no physical conclusion',
    'strict_bootstrap_invalid_evidence_schema': 'duplicate evidence keyword; no physical conclusion',
    'visible_occupied_safe_scan_pilot': 'superseded pilot; not used for final timing',
    'visible_occupied_safe_scan_long_600_timeout': '600 s timeout before refusal; no completed long run',
    'free_low_f600_premature_map_refusal': 'map gate refused during takeoff; not a free-space calibration',
    'free_low_f800_premature_map_refusal': 'map gate refused during takeoff; not a free-space calibration',
    'free_low_f1000_premature_map_refusal': 'map gate refused during takeoff; not a free-space calibration',
    'free_low_f600_prospective_off_truthy': 'non-empty off string enabled strict checking; invalid calibration',
    'free_low_f800_prospective_off_truthy': 'non-empty off string enabled strict checking; invalid calibration',
    'free_low_f1000_prospective_off_truthy': 'non-empty off string enabled strict checking; invalid calibration',
    'free_low_f600_map_gate_still_enabled': 'map gate remained enabled; invalid free-space calibration',
    'free_low_f800_map_gate_still_enabled': 'map gate remained enabled; invalid free-space calibration',
    'free_low_f1000_map_gate_still_enabled': 'map gate remained enabled; invalid free-space calibration',
    'free_low_f600_trigger_inside_disabled_gate': 'frame trigger was scoped inside the disabled map-gate branch; no calibration result',
    'free_low_f600_unguarded_speed_confound': 'disabling GUARDED also changed reference-speed semantics; invalid calibration',
    'free_low_f800_unguarded_speed_confound': 'disabling GUARDED also changed reference-speed semantics; invalid calibration',
    'free_low_f1000_unguarded_speed_confound': 'disabling GUARDED also changed reference-speed semantics; invalid calibration',
}
README = '''# Round-29 supplementary evidence

This package supports an empirical failure analysis, not a claim of a complete real-time runtime-assurance mechanism.

## Layout
- `paper/`: final PDF, compilable source inputs, build log, text/render verification.
- `code/`: controller snapshots and all audit/launcher scripts.
- `results/`: round-29 evidence plus the round-28 run journals carried forward unchanged; round-29 entries override same-named scripts.
- `results/certificate_schedule_r29/`: frame-boundary atomic certificate-effective-interval audit.
- `results/fallback_containment_r29/`: executed-fallback known-free and occupied audits.
- `results/stop_tube_r29/`: directional free-space and wall-contact/sliding decomposition.
- `evidence_summary.json`: compact values used in the paper.
- `SHA256SUMS_r29.txt`: SHA-256 for every payload entry except the manifest itself.
- `excluded_runs.json`: protocol and implementation exclusions; these runs are not pooled into final claims.

## Reproduction
Use the GUI entry `teleop_m1.py --inspection`; direct execution of `campus_inspection.py` is not a valid simulation entry. Run `run_r29.py` with the same Isaac/RTX environment, then run the audit scripts and `readback_r29.py`. Headless execution is not interchangeable with the reported GUI RTX depth pipeline.

Physical contact-free stopping is reported separately from executed CertifiedStop. Occupied-only motion is not evidence of known-free safety. Reference writes, actuator writes, simulation returns and physics-callback returns are distinct timing events. The three free-space tube points and eight wall-contact points are single-seed empirical envelopes, not robust reachable sets.
'''


def main():
    for name in VALID:
        if not (R29 / name / 'summary.json').is_file():
            raise RuntimeError(f'missing final run: {name}')
    verification_src = PAPER / '_verify_r29' / 'verification.json'
    if not verification_src.is_file():
        raise RuntimeError('missing verify_r29 output')
    verify = json.loads(verification_src.read_text(encoding='utf-8'))
    readback = json.loads((R29 / 'readback.json').read_text(encoding='utf-8'))
    schedule = json.loads((RESULTS / 'certificate_schedule_r29' / 'summary.json').read_text(encoding='utf-8'))
    fallback = json.loads((RESULTS / 'fallback_containment_r29' / 'summary.json').read_text(encoding='utf-8'))
    tubes = json.loads((RESULTS / 'stop_tube_r29' / 'summary.json').read_text(encoding='utf-8'))
    evidence = dict(
        schema='r29_evidence_summary_v1',
        positioning='empirical failure analysis; not a demonstrated real-time runtime-assurance method',
        paper=dict(pages=verify['pages'], bytes=verify['bytes'], words=verify['words'],
                   table_pages=verify['table_pages'], missing_required=verify['missing_required'],
                   stale_phrases=verify['stale_phrases'], replacement_glyphs=verify['replacement_glyphs']),
        handover=dict(totals=schedule['totals'], rule=schedule['rule'],
                      successor_rule=schedule['successor_rule'],
                      wall_clock_effective_timestamps_in_historical_logs=False),
        executed_fallback=fallback['runs'],
        free_space=tubes['free_space'],
        wall_contact_sliding=tubes['wall_contact_sliding'],
        real_time=dict(
            blocking_order=dict(index_max_ms=4.1527, query_max_ms=0.6251,
                                gate_max_ms=645.3707, decision_max_ms=649.5234, decisions=823,
                                decision_overruns=823),
            stop_and_scan=dict(scans=450, reference_write_max_ms=7.349, reference_write_overruns=0,
                               physics_return_max_ms=19.981, physics_return_overruns=23,
                               vectorized_vs_legacy=readback.get('vectorized_vs_legacy')),
            conclusion='protective reference write meets the period in 450/450; held physics return misses in 23/450; no end-to-end real-time loop'),
        strict_bootstrap=next(r for r in fallback['runs'] if r['case'] == 'visible_containment_la04_w15'))
    evidence['r29_runs'] = {n: {k: v for k, v in readback['runs'].get(n, {}).items() if k != 'events'} for n in VALID}

    entries = []
    texts = {'README.md': README,
             'evidence_summary.json': json.dumps(evidence, indent=2),
             'excluded_runs.json': json.dumps(EXCLUSIONS, indent=2),
             'r29_verification.json': json.dumps(verify, indent=2)}

    def add(path, arc):
        if not path.is_file():
            raise FileNotFoundError(path)
        entries.append((path, arc))

    add(PAPER / 'main.pdf', 'paper/Physical_AI_20261121_r29.pdf')
    for name in PAPER_FILES:
        candidates = [PAPER / name, RESULTS / 'r3_campus_switch' / name]
        path = next((p for p in candidates if p.is_file()), None)
        if path is None:
            raise FileNotFoundError(f'missing paper source: {name}')
        add(path, f'paper/source/{name}')
    add(PAPER / '_r29_build.log', 'paper/build/_r29_build.log')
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
    for folder in ['certificate_schedule_r29', 'fallback_containment_r29', 'stop_tube_r29']:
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
    for arc, content in texts.items():
        payload[arc] = content.encode('utf-8')

    manifest = [f'{hashlib.sha256(data).hexdigest()}  {arc}' for arc, data in payload.items()]
    manifest_text = '\n'.join(sorted(manifest, key=lambda x: x.split('  ', 1)[1])) + '\n'

    DELIVERY.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(ARCHIVE, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for arc in sorted(payload):
            z.writestr(arc, payload[arc])
        z.writestr('SHA256SUMS_r29.txt', manifest_text)
    digest = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
    (DELIVERY / 'Physical_AI_supplementary_20261121_r29.sha256').write_text(
        f'{digest}  {ARCHIVE.name}\n', encoding='ascii')
    with zipfile.ZipFile(ARCHIVE) as z:
        assert z.testzip() is None
        assert 'paper/Physical_AI_20261121_r29.pdf' in z.namelist()
        assert 'SHA256SUMS_r29.txt' in z.namelist()
        assert 'evidence_summary.json' in z.namelist()
        payload = len(z.namelist())
    print(json.dumps({'archive': str(ARCHIVE), 'sha256': digest, 'files': payload,
                      'bytes': ARCHIVE.stat().st_size}, indent=2))


if __name__ == '__main__':
    main()
