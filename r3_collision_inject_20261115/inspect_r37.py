"""Verify the round-37 PDF against the claims changed in the manuscript."""
from pathlib import Path
import hashlib
import json
import re

import pymupdf

PAPER = Path(__file__).resolve().parent
ROOT = PAPER.parent
PDF = PAPER / 'main.pdf'
OUT = PAPER / '_verify_r37'
BUILD = PAPER / '_build_r37.log'

ledger = json.loads((ROOT / 'results' / 'authorization_stop_r37' / 'ledger.json').read_text(encoding='utf-8'))['summary']
flight = json.loads((ROOT / 'results' / 'flight_audit_r37' / 'summary.json').read_text(encoding='utf-8'))
gbranch = json.loads((ROOT / 'results' / 'geometry_branch_r37' / 'summary.json').read_text(encoding='utf-8'))
gflight = json.loads((ROOT / 'results' / 'geometry_branch_r37' / 'flight_summary.json').read_text(encoding='utf-8'))
future = json.loads((ROOT / 'results' / 'future_fallback_r37' / 'summary.json').read_text(encoding='utf-8'))
cells = json.loads((ROOT / 'results' / 'future_fallback_r37' / 'cell_sets.json').read_text(encoding='utf-8'))
qm = json.loads((ROOT / 'results' / 'policy_matrix_r36' / 'query_matrix.json').read_text(encoding='utf-8'))
pop = json.loads((ROOT / 'results' / 'policy_matrix_r36' / 'query_population.json').read_text(encoding='utf-8'))['summary']
arms = json.loads((ROOT / 'results' / 'branch_acceptance_r36' / 'summary.json').read_text(encoding='utf-8'))['arms']
ta = json.loads((ROOT / 'results' / 'temporal_alignment_r36' / 'summary.json').read_text(encoding='utf-8'))
cont = json.loads((ROOT / 'results' / 'containment_r36' / 'summary.json').read_text(encoding='utf-8'))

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
gp = gbranch['rows']
fa = flight['arms']
ga = gflight['arms']
checks = {
    'pages_at_most_29': doc.page_count <= 29,
    'abstract_under_720_words': abstract_words <= 720,
    'figure_present': 'The gate decomposed at one refusal state' in flat,
    'table_policy2x2_present': '3 × 3 × 3 / partial' in flat and 'exact / strict' in flat,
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
    'branch_centre_145_145': ga['centre']['frames'] == 145 and ga['centre']['uncovered_frames'] == 145,
    'branch_exact_3001_158': ga['exact']['frames'] == 3001 and ga['exact']['uncovered_frames'] == 158,
    'branch_max_unknown_7': ga['centre']['max_unknown'] == 7 and ga['exact']['max_unknown'] == 7,
    'branch_no_contacts': gp['centre']['stop']['contacts'] == 0 and gp['exact']['stop']['contacts'] == 0,
    'future_pose_0214': abs(future['pose_reproduction_error_m'] - 0.00021417469032593717) < 1e-12,
    'future_length_0052': abs(future['execution']['length_m'] - 0.05195360180224083) < 1e-12,
    'future_coverage_899': future['coverage']['uncovered'] == 899 and future['coverage']['frames'] == 900,
    'future_seven_five': future['actual_stop_sweep']['unknown_cubes'] == 7 and future['predicted_lookahead']['unknown_cubes'] == 5,
    'future_no_contact': future['contacts'] == 0,
    'future_cells_lower_three': set(map(tuple, cells['actual_vs_lookahead']['actual_only'])) == {(-0.75, 0.0, 7.5), (0.0, 0.75, 7.5), (0.75, 0.0, 7.5)},
    'future_pred_zero_diff': cells['actual_vs_future_pred']['hausdorff_symmetric_difference'] == 0,
    'matrix_centre_partial_certified': m['centre__partial_evidence']['verdict_lookahead'] == 'certified',
    'matrix_centre_strict_unknown': m['centre__strict_known_free']['verdict_lookahead'] == 'unknown',
    'matrix_exact_partial_certified': m['exact_volume__partial_evidence']['verdict_lookahead'] == 'certified',
    'matrix_exact_strict_unknown': m['exact_volume__strict_known_free']['verdict_lookahead'] == 'unknown',
    'matrix_centre_unknown_264': m['centre__partial_evidence']['unknown_lookahead'] == 264,
    'matrix_exact_unknown_5': m['exact_volume__partial_evidence']['unknown_lookahead'] == 5,
    'population_centre_82_967': pop['counts']['centre_strict']['certified'] == 82 and pop['counts']['centre_strict']['refused'] == 967,
    'population_exact_885_164': pop['counts']['exact_strict']['certified'] == 885 and pop['counts']['exact_strict']['refused'] == 164,
    'population_partial_all_1049': pop['counts']['centre_partial']['certified'] == 1049 and pop['counts']['exact_partial']['certified'] == 1049,
    'population_geometry_803': pop['geometry_disagreement']['strict'] == 803 and pop['geometry_disagreement']['partial'] == 0,
    'arm_centre_partial_progress': abs(arms['centre_partial']['progress_m'] - 24.124574207857425) < 1e-9,
    'arm_exact_partial_progress': abs(arms['exact_partial']['progress_m'] - 24.524531655009717) < 1e-9,
    'arm_partial_covered_900': arms['centre_partial']['known_free_coverage']['known_free_frames'] == 900 and arms['exact_partial']['known_free_coverage']['known_free_frames'] == 900,
    'arm_strict_uncovered_0': arms['centre_strict']['known_free_coverage']['known_free_frames'] == 0 and arms['exact_strict']['known_free_coverage']['known_free_frames'] == 0,
    'arm_no_contacts': all(arms[k]['contacts'] == 0 for k in arms),
    'check_A_endpoint_0_207382': abs(ta['check_A_immediate']['prediction']['end_to_actual_end_m'] - 0.20738230939847987) < 1e-12,
    'check_A_max_dev_4_488e-5': abs(ta['check_A_immediate']['execution']['max_distance_to_prediction_m'] - 4.48814569701504e-05) < 1e-15,
    'check_B_pose_error_0_1006': abs(ta['check_B_lookahead']['pose_error_m'] - 0.10056985039217974) < 1e-12,
    'containment_discrete_22_14': cont['discrete_set']['predicted_unknown'] == 22 and cont['discrete_set']['executed_unknown'] == 14 and cont['discrete_set']['executed_set_subset_predicted'] is True,
    'containment_exec_to_pred_0_156': abs(cont['continuous_swept_volume']['executed_to_predicted_sup_m'] - 0.15602245338442738) < 1e-12,
    'containment_hausdorff_0_3218': abs(cont['continuous_swept_volume']['sampled_hausdorff_m'] - 0.32183505298877174) < 1e-12 and cont['continuous_swept_volume']['contains_executed'] is False,
    'erosion_core_3_7037': abs(cont['erosion']['core_volume_fraction'] - 1/27) < 1e-12,
    'erosion_396': cont['erosion']['refusals']['0.25'] == 558 and 954 - 558 == 396,
    'text_ledger_counts': all(s in flat for s in ['532', '517', '164', '885', '516', '369']),
    'text_stop_not_permit': 'The 369 are the operational converse' in flat,
    'text_flight_audit': '2,953 flight frames' in flat and '5.35%' in flat and '5.26%' in flat and '693' in flat,
    'text_900_not_flight': 'does not certify the 24 m that precedes it' in flat,
    'text_branch': '0.720' in flat and '24.525' in flat and '200/900' in flat and '145/145' in flat and '3,001/158' in flat,
    'text_branch_not_mission': 'not a strict mission' in flat,
    'text_future_table': 'The future state was executed, not only predicted' in flat and 'executed from future' in flat,
    'text_future_899': '899 of its 900 intervals' in flat,
    'text_future_lower_cells': all(s in compact for s in ['(-0.75,0,7.5)', '(0,0.75,7.5)', '(0.75,0,7.5)']),
    'text_analytic_witness': '7.510437' in flat and '7.666459' in flat and '0.156022' in flat,
    'text_sampled_counterexample': '{0,1}' in compact and '0.5' in flat,
    'text_three_names': 'cell-centre distance predicate' in flat and '3×3×3 centre-block predicate' in flat and 'exact closed-volume predicate' in flat,
    'text_803_limit': 'reconstruction-level' in flat and '7,214' in flat and '769' in flat,
    'text_withdraws_old_claim': 'is withdrawn' in flat and 'The exact rule is strictly more conservative' not in flat,
    'text_less_conservative': 'less conservative geometry' in flat,
    'text_scope': 'no independent takeoff guard is claimed' in flat,
    'text_denial': 'Permit = 0' in flat and 'StopTestPassed = 1' in flat and 'CertifiedFallback = 0' in flat,
    'no_unresolved_refs': '??' not in flat,
    'no_overfull': 'Overfull' not in BUILD.read_text(encoding='utf-8', errors='replace'),
    'no_undefined': 'Undefined control sequence' not in BUILD.read_text(encoding='utf-8', errors='replace'),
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
