"""Verify the round-38 PDF against the claims changed in the manuscript."""
from pathlib import Path
import hashlib
import json
import re

import pymupdf

PAPER = Path(__file__).resolve().parent
ROOT = PAPER.parent
PDF = PAPER / 'main.pdf'
OUT = PAPER / '_verify_r38'
BUILD = PAPER / '_build_reposition.log'

ledger = json.loads((ROOT / 'results' / 'authorization_stop_r37' / 'ledger.json').read_text(encoding='utf-8'))['summary']
flight = json.loads((ROOT / 'results' / 'flight_audit_r37' / 'summary.json').read_text(encoding='utf-8'))
gbranch = json.loads((ROOT / 'results' / 'geometry_branch_r37' / 'summary.json').read_text(encoding='utf-8'))
gflight = json.loads((ROOT / 'results' / 'geometry_branch_r37' / 'flight_summary.json').read_text(encoding='utf-8'))
future = json.loads((ROOT / 'results' / 'future_fallback_r37' / 'summary.json').read_text(encoding='utf-8'))
cells = json.loads((ROOT / 'results' / 'future_fallback_r37' / 'cell_sets.json').read_text(encoding='utf-8'))
permit = json.loads((ROOT / 'results' / 'permit_interval_r38' / 'summary.json').read_text(encoding='utf-8'))
cont = json.loads((ROOT / 'results' / 'future_fallback_r37' / 'continuous_inclusion_r38.json').read_text(encoding='utf-8'))
certled = json.loads((ROOT / 'results' / 'certificate_ledger_r38' / 'ledger.json').read_text(encoding='utf-8'))
frozen = json.loads((ROOT / 'results' / 'frozen_geometry_r38' / 'audit.json').read_text(encoding='utf-8'))
dense = json.loads((ROOT / 'results' / 'future_hausdorff_r38' / 'summary.json').read_text(encoding='utf-8'))
qm = json.loads((ROOT / 'results' / 'policy_matrix_r36' / 'query_matrix.json').read_text(encoding='utf-8'))
pop = json.loads((ROOT / 'results' / 'policy_matrix_r36' / 'query_population.json').read_text(encoding='utf-8'))['summary']
arms = json.loads((ROOT / 'results' / 'branch_acceptance_r36' / 'summary.json').read_text(encoding='utf-8'))['arms']

doc = pymupdf.open(PDF)
pages = [p.get_text() for p in doc]
text = '\n'.join(pages)
flat = re.sub(r'\s+', ' ', text)
compact = re.sub(r'\s+', '', text).replace('−', '-')
lower = flat.lower()

first = pages[0]
abstract = first.split('Abstract—', 1)[1].split('I. INTRODUCTION', 1)[0]
word_re = re.compile(r"[A-Za-z0-9][A-Za-z0-9'’\-\.]*")
words = len(word_re.findall(flat))
abstract_words = len(word_re.findall(abstract))

m = qm['matrix']
fa = flight['arms']
ga = gflight['arms']
gp = gbranch['rows']
pd = permit['decision']
pt = permit['temporal_gap']
pe = permit['executed_pre_future']
pa = permit['decision_audit']

checks = {
    'pages_exactly_28': doc.page_count == 28,
    'abstract_under_720_words': abstract_words <= 720,
    'figure_evidence_chain_present': 'The evidence chain, with populations kept apart' in flat,
    'figure_has_13_after_clear': '13 after CLEAR' in flat,
    'table_protocol_present': 'A REUSABLE AUDIT PROTOCOL APPLIED TO THIS MISSION' in flat,
    'table_protocol_six_fields': all(s in flat.lower() for s in ['input and checked object', 'claimed interval and map version', 'independent execution test']),
    'ledger_1049': ledger['clear_queries'] == 1049,
    'ledger_532_517': ledger['auth_refused'] == 532 and ledger['auth_passed'] == 517,
    'ledger_164_885': ledger['stop_refused'] == 164 and ledger['stop_passed'] == 885,
    'ledger_516_369_1_163': ledger['both_pass'] == 516 and ledger['auth_fail_stop_pass'] == 369 and ledger['auth_pass_stop_fail'] == 1 and ledger['both_fail'] == 163,
    'ledger_arithmetic': ledger['auth_refused'] == ledger['both_fail'] + ledger['auth_fail_stop_pass'] and ledger['stop_refused'] == ledger['both_fail'] + ledger['auth_pass_stop_fail'],
    'flight_centre_158': fa['centre_partial']['uncovered_frames'] == 158 and abs(fa['centre_partial']['uncovered_fraction'] - 0.05350491026075178) < 1e-12,
    'flight_exact_158': fa['exact_partial']['uncovered_frames'] == 158 and abs(fa['exact_partial']['uncovered_fraction'] - 0.052649116961012994) < 1e-12,
    'flight_common_536_693': fa['centre_partial']['uncovered_groups'][0]['start'] == 536 and fa['centre_partial']['uncovered_groups'][0]['end'] == 693 and fa['exact_partial']['uncovered_groups'][0]['start'] == 536 and fa['exact_partial']['uncovered_groups'][0]['end'] == 693,
    'branch_centre_720_200': abs(gp['centre']['stop']['progress_from_first_query_m'] - 0.7198983944196649) < 1e-12 and gp['centre']['stop']['coverage']['known_free_frames'] == 200,
    'branch_exact_24525_900': abs(gp['exact']['stop']['progress_from_first_query_m'] - 24.524531655009717) < 1e-9 and gp['exact']['stop']['coverage']['known_free_frames'] == 900,
    'branch_centre_267_405': gp['centre']['strict_decision']['unknown_cells'] == 267 and gp['centre']['strict_decision']['cells'] == 405,
    'branch_exact_0_8': gp['exact']['strict_decision']['unknown_cells'] == 0 and gp['exact']['strict_decision']['cells'] == 8,
    'branch_centre_145_145': ga['centre']['frames'] == 145 and ga['centre']['uncovered_frames'] == 145,
    'branch_exact_3001_158': ga['exact']['frames'] == 3001 and ga['exact']['uncovered_frames'] == 158,
    'branch_exact_305_462': ga['exact']['uncovered_groups'][0]['start'] == 305 and ga['exact']['uncovered_groups'][0]['end'] == 462,
    'branch_max_unknown_7': ga['centre']['max_unknown'] == 7 and ga['exact']['max_unknown'] == 7,
    'branch_no_contacts': gp['centre']['stop']['contacts'] == 0 and gp['exact']['stop']['contacts'] == 0,
    'permit_sample_450': pd['sample'] == 450 and pd['frame'] == 449,
    'permit_cert_8_0_0': pd['checked_cells'] == 8 and pd['unknown_cells'] == 0 and pd['occupied_cells'] == 0 and pd['certificate_cells'] == 8,
    'permit_certificate_unknown_occupied_0': pd['certificate_unknown_cells'] == 0 and pd['certificate_occupied_cells'] == 0,
    'permit_gap_24_04': pt['frames'] == 24 and abs(pt['certificate_starts_after_s'] - 0.4) < 1e-12 and abs(pt['distance_m'] - 0.19515794374525966) < 1e-12,
    'permit_pre_24_13': pe['frames'] == 24 and pe['unfree_frames'] == 13 and pe['first_unfree_frame'] == 450 and pe['last_unfree_frame'] == 462,
    'permit_unknown_three_cells': set(map(tuple, pe['unknown_cells'])) == {(0.0, 0.0, 7.5), (0.75, 0.0, 7.5), (0.75, 0.0, 8.25)},
    'permit_intersection_empty': pe['certificate_bad_intersection'] == [],
    'permit_max_unknown_3': pe['max_unknown'] == 3,
    'permit_nearest_0_342': abs(pe['min_distance_m'] - 0.3419732372989679) < 1e-12,
    'permit_decisions_120': len(pa) == 120,
    'permit_only_sample450_gap': sum(1 for r in pa if r['unfree_frames'] > 0) == 1 and pa[0]['sample'] == 450 and pa[0]['unfree_frames'] == 13,
    'certificate_ledger_119': certled['certified_queries'] == 119 and certled['total_executed_frames'] == 2737,
    'certificate_ledger_uncovered_12': certled['total_uncovered_frames'] == 12 and certled['intervals_with_uncovered'] == 1,
    'certificate_ledger_one_body_unknown': certled['queries_body_unknown_at_query'] == 1,
    'certificate_ledger_unknown_cell_frames': certled['rows'][0]['unknown_cell_frames'] == 31,
    'certificate_ledger_final_reject_3306': certled['final_query']['sample'] == 3306 and certled['final_query']['verdict'] == 'occupied',
    'frozen_geometry_11': frozen['snapshots'] == 11 and frozen['reproduced'] == 11,
    'frozen_geometry_disagreements_11': frozen['disagreements'] == 11,
    'frozen_geometry_all_cases': len(frozen['cases']) == 5,
    'continuous_dense_bound': abs(dense['sampling_step_m'] - 0.0002) < 1e-15 and abs(dense['sampling_error_bound_m'] - 0.0001) < 1e-15,
    'continuous_dense_actual_to_pred': abs(dense['predicted_from_future']['directed_hausdorff_actual_to_pred_m'] - 0.0035507668504905273) < 1e-12,
    'continuous_dense_pred_to_actual': abs(dense['predicted_from_future']['directed_hausdorff_pred_to_actual_m'] - 0.024439312536230745) < 1e-12,
    'continuous_neither_contains': (not dense['predicted_from_future']['actual_tube_subset_pred']
                                    and not dense['predicted_from_future']['pred_tube_subset_actual']),
    'continuous_actual_to_pred_3_551mm': abs(cont['actual_to_predicted_max_m'] - 0.0035507668504905273) < 1e-15,
    'continuous_pred_to_actual_24_439mm': abs(cont['predicted_to_actual_max_m'] - 0.024439312536230745) < 1e-15,
    'continuous_actual_length_0_05195': abs(cont['actual_length_m'] - 0.05195360180224083) < 1e-15,
    'continuous_pred_brake_0_04370': abs(cont['predicted_brake_m'] - 0.043702787263287246) < 1e-15,
    'future_pose_0214': abs(future['pose_reproduction_error_m'] - 0.00021417469032593717) < 1e-12,
    'future_length_0052': abs(future['execution']['length_m'] - 0.05195360180224083) < 1e-12,
    'future_coverage_899': future['coverage']['uncovered'] == 899 and future['coverage']['frames'] == 900,
    'future_seven_five': future['actual_stop_sweep']['unknown_cubes'] == 7 and future['predicted_lookahead']['unknown_cubes'] == 5,
    'future_no_contact': future['contacts'] == 0,
    'future_cells_lower_three': set(map(tuple, cells['actual_vs_lookahead']['actual_only'])) == {(-0.75, 0.0, 7.5), (0.0, 0.75, 7.5), (0.75, 0.0, 7.5)},
    'matrix_2x2': m['centre__strict_known_free']['verdict_lookahead'] == 'unknown' and m['exact_volume__strict_known_free']['verdict_lookahead'] == 'unknown' and m['centre__partial_evidence']['verdict_lookahead'] == 'certified' and m['exact_volume__partial_evidence']['verdict_lookahead'] == 'certified',
    'population_centre_82_967': pop['counts']['centre_strict']['certified'] == 82 and pop['counts']['centre_strict']['refused'] == 967,
    'population_exact_885_164': pop['counts']['exact_strict']['certified'] == 885 and pop['counts']['exact_strict']['refused'] == 164,
    'population_geometry_803': pop['geometry_disagreement']['strict'] == 803 and pop['geometry_disagreement']['partial'] == 0,
    'arm_partial_covered_900': arms['centre_partial']['known_free_coverage']['known_free_frames'] == 900 and arms['exact_partial']['known_free_coverage']['known_free_frames'] == 900,
    'arm_strict_uncovered_0': arms['centre_strict']['known_free_coverage']['known_free_frames'] == 0 and arms['exact_strict']['known_free_coverage']['known_free_frames'] == 0,
    'title_mcg': 'Certifying the Motion, Not the Query' in first,
    'abstract_under_400_words': abstract_words <= 400,
    'mcg_named': 'Motion-Certified Gating (MCG)' in abstract,
    'certificate_tuple_fields': all(s in flat for s in ['map prefix', 'swept body', 'observation time', 'validity bound', 'fallback policy']),
    'validity_conditions_c1_c2_c3': all(s in flat for s in ['(C1)', '(C2)', '(C3)']),
    'stop_is_fallback_object': 'fallback object inside C3' in flat and 'never the permit test' in flat,
    'prop_query_motion_gap': 'Proposition 2 (query-to-motion gap)' in flat,
    'conclusion_present': 'VIII. CONCLUSION' in flat,
    'no_old_failure_title': 'The False Certificate' not in flat,
    'no_failure_positioning': not any(s in lower for s in ['failure analysis', 'empirical failure', 'diagnostic paper', 'what this paper is not']),
    'text_object_level_intervention': 'object-level intervention' in flat,
    'text_13_subsequent_frames': '13 subsequent frames' in flat,
    'text_certificate_ledger': 'per-interval certificate ledger' in flat and '2,737 executed frames' in flat and '31 unknown cell-frames' in flat,
    'text_certificate_ledger_uncovered': '12 uncovered frames' in flat,
    'text_3_551_24_439': '3.551' in flat and '24.439' in flat,
    'text_frozen_11': '11 of 11' in flat,
    'text_timing_boundary': '0.339' in flat and '168.6' in flat,
    'text_no_unresolved_refs': '??' not in flat,
    'no_overfull': 'Overfull' not in BUILD.read_text(encoding='utf-8', errors='replace'),
    'no_undefined': 'Undefined control sequence' not in BUILD.read_text(encoding='utf-8', errors='replace'),
    'no_latex_error': 'LaTeX Error' not in BUILD.read_text(encoding='utf-8', errors='replace'),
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
    page.get_pixmap(dpi=110).save(OUT / f'page_{i:02d}.png')

if not out['all_checks_pass']:
    raise SystemExit(json.dumps(out, indent=2))
print(json.dumps(out, indent=2))
