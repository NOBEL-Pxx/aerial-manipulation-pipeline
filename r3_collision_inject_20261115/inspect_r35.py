"""Verify the round-35 PDF against the claims added or changed in the manuscript.

The checks combine the rendered text with the three result files introduced in
this round: the predicted-versus-executed stop-sweep comparison, the paired gate
branch, and the voxel-resolution sensitivity of the 954 offline refusals.
"""
from pathlib import Path
import hashlib
import json
import re

import pymupdf

PAPER = Path(__file__).resolve().parent
ROOT = PAPER.parent
PDF = PAPER / 'main.pdf'
OUT = PAPER / '_verify_r35'
BUILD = PAPER / '_build_r35.log'

sweep = json.loads((ROOT / 'results' / 'exact_gate_audit_r35' / 'summary.json').read_text(encoding='utf-8'))
branch = json.loads((ROOT / 'results' / 'gate_branch_r35' / 'branch.json').read_text(encoding='utf-8'))
res = json.loads((ROOT / 'results' / 'continuous_volume_r35' / 'resolution.json').read_text(encoding='utf-8'))

doc = pymupdf.open(PDF)
text = '\n'.join(p.get_text() for p in doc)
flat = re.sub(r'\s+', ' ', text)
compact = re.sub(r'\s+', '', text)
lower = flat.lower()

first = doc[0].get_text()
abstract = first.split('Abstract—', 1)[1].split('I. INTRODUCTION', 1)[0]

word_re = re.compile(r"[A-Za-z0-9][A-Za-z0-9'’\-\.]*")
words = len(word_re.findall(flat))
abstract_words = len(word_re.findall(abstract))

r_env = sweep['audit']['r_env']
r_wide = sweep['audit']['r_wide'] if 'r_wide' in sweep['audit'] else sweep['audit'].get('r_env_eps', {})

checks = {
    'pages_25': doc.page_count == 25,
    'abstract_under_720_words': abstract_words <= 720,
    'term_acceptance': 'physical stop acceptance test' in flat,
    'definition_renamed': 'Definition 2 (fixed-window physical stop acceptance test' in flat,
    'certified_stop_contract': 'CertifiedStop' in flat,
    'stop_test_not_certified': 'passes Definition 2 and is not a CertifiedStop' in flat,
    'exact_stop_900': 'all 900 intervals outside known-free coverage' in flat,
    'exact_stop_seven': 'seven unlabelled cubes at' in flat,
    'exact_stop_fourteen': 'fourteen at 0.641' in flat,
    'exact_stop_68_437': '68.437' in flat,
    'sweep_counts_5_7': r_env['predicted_unknown'] == 5 and r_env['executed_unknown'] == 7,
    'sweep_intersection_4': r_env['intersection'] == 4,
    'sweep_missed_three': len(r_env['missed_by_prediction']) == 3,
    'sweep_predicted_only_one': len(r_env['predicted_only']) == 1,
    'sweep_wide_22_14': r_wide['predicted_unknown'] == 22 and r_wide['executed_unknown'] == 14,
    'sweep_wide_nested': r_wide['executed_unknown'] <= r_wide['predicted_unknown'],
    'sweep_json_brake_len': abs(sweep['prediction']['length_m'] - 0.20884810682642352) < 1e-12,
    'sweep_json_exec_len': abs(sweep['execution']['length_m'] - 0.08465647840164695) < 1e-12,
    'sweep_json_exec_rise': abs(sweep['execution']['rise_m'] - 0.0014657974243164062) < 1e-12,
    'sweep_text_brake_len': '0.2088' in flat,
    'sweep_text_exec_len': '0.08466' in flat,
    'sweep_text_exec_rise': '0.001466' in flat,
    'sweep_text_endpoint': '0.3634' in flat,
    'sweep_text_max_distance': '0.1560' in flat,
    'sweep_text_coords': all(s.replace(' ', '') in compact.replace('−', '-') for s in
                             ['(-0.75,0,7.5)', '(0,0.75,7.5)', '(0.75,0,7.5)', '(0,0,9.0)']),
    'sweep_text_subset': '14⊆22' in compact,
    'branch_json_same_map': all(branch['centre']['first_map'][k] == branch['exact']['first_map'][k]
                                for k in ('free', 'occupied')),
    'branch_json_same_pose': branch['same_first_pose'] is True,
    'branch_json_same_verdict': branch['same_guarded_verdict'] is True,
    'branch_json_differs': branch['decisive_verdict_differs'] is True,
    'branch_json_centre_progress': abs(branch['centre']['outcome']['horizontal_progress_m'] - 24.598796457739038) < 1e-9,
    'branch_json_exact_progress': branch['exact']['outcome']['horizontal_progress_m'] < 1e-5,
    'branch_json_no_contacts': branch['centre']['outcome']['contact_events'] == 0 and branch['exact']['outcome']['contact_events'] == 0,
    'branch_table_centre': '24.599' in flat and '0.877' in flat,
    'branch_table_exact': '0.000' in flat and '24.980' in flat,
    'branch_text_same_state': 'same state, map and pose' in flat,
    'denial_conjunction': 'Permit = 0' in flat and 'StopTestPassed = 1' in flat and 'CertifiedFallback = 0' in flat,
    'denial_heading': 'Denial does not imply a certified fallback' in flat,
    'timing_host_transient': 'host-scheduling transient' in lower,
    'timing_no_trace': 'no scheduler log' in lower,
    'timing_hypothesis': 'preemption is a plausible hypothesis' in lower,
    'timing_full_max': 'full max' in lower,
    'tail_282_6': '282.6' in flat,
    'tail_67_4': '67.4' in flat,
    'tail_repeat_0_59': '0.59' in flat,
    'tail_repeat_2_25': '2.25' in flat,
    'tail_not_reproduce': 'did not reproduce' in flat,
    'wcet_not_bound': 'does not bound' in flat,
    'resolution_1049_954': res['clear_queries'] == 1049 and res['base_refusals'] == 954,
    'resolution_coarse_all': res['coarse_1p5_refusals'] == 1049,
    'resolution_fine_same': res['fine_0p375_refusals'] == 954,
    'resolution_erosion': res['erosion_refusals'] == {'0.125': 844, '0.25': 558, '0.35': 302},
    'resolution_median': abs(res['penetration_m']['quantiles']['0.5'] - 0.324869) < 1e-9,
    'resolution_p90': abs(res['penetration_m']['quantiles']['0.9'] - 0.5797263) < 1e-9,
    'resolution_text_1049': '1,049' in flat,
    'resolution_text_954': '954' in flat,
    'resolution_text_erosion': '844/558/302' in flat,
    'resolution_text_median': '0.3249' in flat,
    'takeoff_climb_6_643': '6.643' in flat,
    'scope_mission_legs': 'SafetyScope' in flat,
    'no_independent_guard': 'no independent takeoff guard is claimed' in flat,
    'cold_start_unproven': 'is unproven' in flat,
    'zero_utility': 'zero horizontal task progress' in flat,
    'failure_analysis_not_method': 'not a demonstrated runtime assurance method' in flat,
    'no_old_certified_safe': 'certified safe' not in lower,
    'no_old_certified_terminal': 'certified terminal state' not in lower,
    'no_old_15s_certified_stop': '15 s certified stop' not in lower,
    'no_old_seven_certified': 'seven certified' not in lower,
    'no_overfull': 'Overfull' not in BUILD.read_text(encoding='utf-8', errors='replace'),
}

out = dict(
    pdf=str(PDF),
    pages=doc.page_count,
    bytes=PDF.stat().st_size,
    sha256=hashlib.sha256(PDF.read_bytes()).hexdigest(),
    words=words,
    abstract_words=abstract_words,
    checks=checks,
    failed=[k for k, v in checks.items() if not v],
    all_checks_pass=all(checks.values()),
)

OUT.mkdir(exist_ok=True)
(OUT / 'verification.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
for i, page in enumerate(doc, 1):
    pix = page.get_pixmap(dpi=110)
    pix.save(OUT / f'page_{i:02d}.png')

if not out['all_checks_pass']:
    raise SystemExit(json.dumps(out, indent=2))
print(json.dumps(out, indent=2))
