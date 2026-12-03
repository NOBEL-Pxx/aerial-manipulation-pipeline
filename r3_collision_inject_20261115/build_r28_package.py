"""Build and independently read back the round-28 supplementary archive."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import zipfile

PAPER = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115')
ROOT = PAPER.parent
DELIVERY = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
OLD_ZIP = DELIVERY / 'Physical_AI_supplementary_20261121_r27.zip'
NEW_ZIP = DELIVERY / 'Physical_AI_supplementary_20261121_r28.zip'
NEW_PDF = DELIVERY / 'Physical_AI_20261121_r28.pdf'
STAGE = PAPER / '_package_r28'
PYTHON = Path(r'D:\Software\Miniconda3\envs\vla\python.exe')

APPEND = r'''

## 8. Round-28 physical closure experiments (2026-11-21)

The round-27 package is retained unchanged above. This build adds the three missing physical
measurements. Only the corrected `*_w15` closed-loop directories are evidence for the paper.

### State re-flights

`results/state_refly_20261121/` contains six historical refusal states, two earlier certified
states, and four pre-contact timing probes. Each GUI re-flight restores the recorded trigger
frame, applies the fixed-anchor brake, and continues for 15 s. `readback.json` is the per-state
readback; `low_speed_readback.json` is the model-versus-physics comparison.

Across the eight low-speed states, speed is 0.126801--0.134041 m/s, model stop distance is
0.062417--0.066151 m, and maximum three-dimensional excursion from the frozen anchor is
0.147817--0.148608 m. The model underestimates excursion by 82.283--85.501 mm on 8/8 states;
2/8 pass the complete stop window and 8/8 had already contacted before the trigger. These are
wall-contact/sliding-regime measurements, not a universal one-dimensional braking law. Of the
four pre-contact probes, three have no contact and one has contact. First contact in the
reference trajectory is frame 3,615, so the six historical re-flights do not establish avoidance
of first contact. The invalid headless trajectory probe is excluded.

### Corrected predictive closed loop

`results/closed_loop_20261121/PREREG_CORRECTED.json` records the protocol and the v1 errata.
The v1 pilot is not used: its braking sweep pointed along `-v`, its launcher allowed unknown
cells despite the preregistered veto, and its update copied complete sets. The corrected runs
sweep along `+v`, apply true in-place deltas, separate `unknown=veto` from occupied-only
sensitivity, and always complete a 15 s window.

`readback_corrected.json` covers exactly five arms:

* strict known-free containment, 0.4 s lookahead: refusal at frame 306 on 324 unknown cells,
  0.2 mm horizontal mission progress, contact-free stop;
* occupied-only, 0.4 s: refusal at frame 3,258, minimum centre clearance 1.0893 m;
* occupied-only, 0 s: refusal at frame 3,282, minimum clearance 0.8967 m;
* map gate plus occupied-only check: map refusal at frame 3,234, minimum clearance 1.2819 m;
* unseen occupied-only negative control: no refusal, 200 contact events and 1,596 contact frames.

Prediction therefore fires 24 frames earlier and buys 0.1926 m against the reactive form of the
same occupied-only rule. It does not fire while the map gate still permits, and is not evidence
of improvement over that map gate. Strict containment demonstrates the executed
refusal--withdrawal--fallback chain but no useful mission progress.

Across all five runs, 21,195 in-loop index updates peak at 4.1527 ms with zero 16.67 ms overruns;
823 stop queries peak at 0.6251 ms. The full gate block peaks at 645.3707 ms and the worst
complete decision at 649.5234 ms; all 823 decision blocks overrun. Thus the new components fit
the 60 Hz callback, but the perception--mapping--gate chain does not. Timings were measured with
other GPU/CUDA work active and are loaded-host upper bounds, not an idle-machine benchmark.

`results/live_index_equiv_20261121/summary.json` is an independent differential test over 60
map updates and 6,000 queries: zero verdict or first-offence disagreements and zero set-equality
failures. A post-flight patch corrects `first_offence_m` bookkeeping when unknown cells are
allowed; it does not alter permit verdicts. Stored flight timings are the original measured
values. The final shipped implementation is the one tested by the differential audit.

### Re-run the new readbacks after extraction

From the extracted package root, with Python and NumPy available:

```powershell
$env:PHYSICAL_AI_ROOT = (Get-Location).Path
python code/audit_refly_low_speed.py
python code/audit_closed_loop_corrected.py
python code/audit_live_index_equiv.py
```

The build ran all three inside this package and compared the first two JSON products with the
original readbacks. The differential audit must report `disagreements: 0`. All physical flights
remain one scene and one seed; no robust disturbance-set or multi-seed claim is added.
'''


def copy_file(source, target):
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def main():
    if STAGE.exists():
        raise RuntimeError(f'Staging directory already exists; inspect before reuse: {STAGE}')
    STAGE.mkdir(parents=True)
    with zipfile.ZipFile(OLD_ZIP) as archive:
        archive.extractall(STAGE)

    code_names = [
        'run_state_refly.py', 'audit_refly_low_speed.py', 'run_closed_loop.py',
        'audit_closed_loop_corrected.py', 'audit_live_index_equiv.py',
    ]
    for name in code_names:
        copy_file(PAPER / name, STAGE / 'code' / name)
    copy_file(ROOT / 'live_index.py', STAGE / 'code' / 'live_index.py')
    copy_file(ROOT / 'campus_inspection.py', STAGE / 'code' / 'campus_inspection.py')
    copy_file(PAPER / 'build_r28_package.py', STAGE / 'code' / 'build_r28_package.py')

    state_src = ROOT / 'results/state_refly_20261121'
    for source in state_src.rglob('*'):
        if not source.is_file():
            continue
        relative = source.relative_to(state_src)
        if '_headless_probe_g1_3732' in relative.parts or 'source' in relative.parts:
            continue
        if '__pycache__' in relative.parts:
            continue
        copy_file(source, STAGE / 'results/state_refly_20261121' / relative)

    closed_src = ROOT / 'results/closed_loop_20261121'
    for name in ('PREREG_CORRECTED.json', 'readback_corrected.json'):
        copy_file(closed_src / name, STAGE / 'results/closed_loop_20261121' / name)
    for directory in closed_src.iterdir():
        if directory.is_dir() and directory.name.endswith('_w15'):
            for source in directory.rglob('*'):
                if source.is_file() and '__pycache__' not in source.parts:
                    copy_file(source, STAGE / 'results/closed_loop_20261121' / directory.name / source.name)
    copy_file(PAPER / '_closed_loop_corrected.log', STAGE / 'results/closed_loop_20261121/run.log')
    copy_file(ROOT / 'results/live_index_equiv_20261121/summary.json',
              STAGE / 'results/live_index_equiv_20261121/summary.json')

    readme = STAGE / 'README.md'
    text = readme.read_text(encoding='utf-8')
    text = text.replace('round-27 build, 2026-11-21', 'round-28 build, 2026-11-21', 1)
    readme.write_text(text + APPEND, encoding='utf-8', newline='\n')

    # Recompute the new summaries from the extracted package, not from the source tree.
    expected_low = read_json(state_src / 'low_speed_readback.json')
    expected_closed = read_json(closed_src / 'readback_corrected.json')
    env = os.environ.copy()
    env['PHYSICAL_AI_ROOT'] = str(STAGE)
    logs = {}
    for name in ('audit_refly_low_speed.py', 'audit_closed_loop_corrected.py', 'audit_live_index_equiv.py'):
        proc = subprocess.run([str(PYTHON), str(STAGE / 'code' / name)], cwd=STAGE, env=env,
                              text=True, capture_output=True, timeout=120)
        logs[name] = dict(returncode=proc.returncode, stdout=proc.stdout[-4000:], stderr=proc.stderr[-4000:])
        if proc.returncode:
            raise RuntimeError(f'{name} failed inside package: {proc.stdout}\n{proc.stderr}')
    actual_low = read_json(STAGE / 'results/state_refly_20261121/low_speed_readback.json')
    actual_closed = read_json(STAGE / 'results/closed_loop_20261121/readback_corrected.json')
    actual_equiv = read_json(STAGE / 'results/live_index_equiv_20261121/summary.json')
    verification = dict(
        schema='r28_package_verification_v1',
        low_speed_json_exact_match=actual_low == expected_low,
        closed_loop_json_exact_match=actual_closed == expected_closed,
        live_index_disagreements=actual_equiv['disagreements'],
        live_index_queries=actual_equiv['queries'],
        paper=json.loads((PAPER / '_verify_r28/verification.json').read_text(encoding='utf-8')),
        commands=logs,
    )
    if not verification['low_speed_json_exact_match'] or not verification['closed_loop_json_exact_match']:
        raise RuntimeError('Packaged readback differs from source readback')
    if actual_equiv['disagreements']:
        raise RuntimeError('Packaged differential audit has disagreements')
    (STAGE / 'r28_verification.json').write_text(json.dumps(verification, indent=2), encoding='utf-8')

    checksums = []
    for path in sorted(p for p in STAGE.rglob('*') if p.is_file()):
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        checksums.append(f'{digest}  {path.relative_to(STAGE).as_posix()}')
    (STAGE / 'SHA256SUMS_r28.txt').write_text('\n'.join(checksums) + '\n', encoding='utf-8')

    shutil.copy2(PAPER / 'main.pdf', NEW_PDF)
    with zipfile.ZipFile(NEW_ZIP, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
        for path in sorted(p for p in STAGE.rglob('*') if p.is_file()):
            archive.write(path, path.relative_to(STAGE).as_posix())
    with zipfile.ZipFile(NEW_ZIP) as archive:
        bad = archive.testzip()
        entries = len(archive.infolist())
    if bad is not None:
        raise RuntimeError(f'Archive CRC failure: {bad}')
    report = dict(pdf=str(NEW_PDF), pdf_bytes=NEW_PDF.stat().st_size,
                  zip=str(NEW_ZIP), zip_bytes=NEW_ZIP.stat().st_size,
                  entries=entries, crc_error=bad,
                  packaged_readbacks_exact=True, live_index_disagreements=0)
    (PAPER / '_r28_package_report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
