"""Verify the round-36 PDF against the claims changed in the manuscript."""
from pathlib import Path
import hashlib
import json
import re

import pymupdf

PAPER = Path(__file__).resolve().parent
ROOT = PAPER.parent
PDF = PAPER / 'main.pdf'
OUT = PAPER / '_verify_r36'
BUILD = PAPER / '_build_r36.log'

qm = json.loads((ROOT / 'results' / 'policy_matrix_r36' / 'query_matrix.json').read_text(encoding='utf-8'))
pop = json.loads((ROOT / 'results' / 'policy_matrix_r36' / 'query_population.json').read_text(encoding='utf-8'))['summary']
arms_all = json.loads((ROOT / 'results' / 'branch_acceptance_r36' / 'summary.json').read_text(encoding='utf-8'))
arms = arms_all['arms']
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
checks = {
    'pages_26': doc.page_count == 26,
    'abstract_under_720_words': abstract_words <= 720,
    'figure_present': 'The gate decomposed at one refusal state' in flat,
    'table_policy2x2_present': 'centre / partial' in flat and 'exact / strict' in flat,
    'matrix_centre_partial_certified': m['centre__partial_evidence']['verdict_lookahead'] == 'certified',
    'matrix_centre_strict_unknown': m['centre__strict_known_free']['verdict_lookahead'] == 'unknown',
    'matrix_exact_partial_certified': m['exact_volume__partial_evidence']['verdict_lookahead'] == 'certified',
    'matrix_exact_strict_unknown': m['exact_volume__strict_known_free']['verdict_lookahead'] == 'unknown',
    'matrix_centre_unknown_264': m['centre__partial_evidence']['unknown_lookahead'] == 264,
    'matrix_exact_unknown_5': m['exact_volume__partial_evidence']['unknown_lookahead'] == 5,
    'population_1049': pop['clear_queries'] == 1049,
    'population_centre_82_967': pop['counts']['centre_strict']['certified'] == 82 and pop['counts']['centre_strict']['refused'] == 967,
    'population_exact_885_164': pop['counts']['exact_strict']['certified'] == 885 and pop['counts']['exact_strict']['refused'] == 164,
    'population_partial_all_1049': pop['counts']['centre_partial']['certified'] == 1049 and pop['counts']['exact_partial']['certified'] == 1049,
    'population_geometry_803': pop['geometry_disagreement']['strict'] == 803 and pop['geometry_disagreement']['partial'] == 0,
    'arm_centre_partial_progress': abs(arms['centre_partial']['progress_m'] - 24.124574207857425) < 1e-9,
    'arm_exact_partial_progress': abs(arms['exact_partial']['progress_m'] - 24.524531655009717) < 1e-9,
    'arm_partial_covered_900': arms['centre_partial']['known_free_coverage']['known_free_frames'] == 900 and arms['exact_partial']['known_free_coverage']['known_free_frames'] == 900,
    'arm_strict_uncovered_0': arms['centre_strict']['known_free_coverage']['known_free_frames'] == 0 and arms['exact_strict']['known_free_coverage']['known_free_frames'] == 0,
    'arm_strict_zero_progress': arms['centre_strict']['progress_m'] == 0.0 and arms['exact_strict']['progress_m'] == 0.0,
    'arm_no_contacts': all(arms[k]['contacts'] == 0 for k in arms),
    'check_A_endpoint_0_207382': abs(ta['check_A_immediate']['prediction']['end_to_actual_end_m'] - 0.20738230939847987) < 1e-12,
    'check_A_max_dev_4_488e-5': abs(ta['check_A_immediate']['execution']['max_distance_to_prediction_m'] - 4.48814569701504e-05) < 1e-15,
    'check_A_seven_seven': ta['check_A_immediate']['r_env']['predicted_unknown'] == 7 and ta['check_A_immediate']['r_env']['executed_unknown'] == 7 and ta['check_A_immediate']['r_env']['intersection'] == 7,
    'check_B_pose_error_0_1006': abs(ta['check_B_lookahead']['pose_error_m'] - 0.10056985039217974) < 1e-12,
    'check_B_five_eight_three': ta['check_B_lookahead']['r_env']['lookahead_predicted_unknown'] == 5 and ta['check_B_lookahead']['r_env']['future_predicted_unknown'] == 8 and len(ta['check_B_lookahead']['r_env']['future_only']) == 3,
    'containment_discrete_22_14': cont['discrete_set']['predicted_unknown'] == 22 and cont['discrete_set']['executed_unknown'] == 14 and cont['discrete_set']['executed_set_subset_predicted'] is True,
    'containment_exec_to_pred_0_156': abs(cont['continuous_swept_volume']['executed_to_predicted_sup_m'] - 0.15602245338442738) < 1e-12,
    'containment_hausdorff_0_3218': abs(cont['continuous_swept_volume']['sampled_hausdorff_m'] - 0.32183505298877174) < 1e-12 and cont['continuous_swept_volume']['contains_executed'] is False,
    'erosion_core_3_7037': abs(cont['erosion']['core_volume_fraction'] - 1/27) < 1e-12,
    'erosion_396': cont['erosion']['refusals']['0.25'] == 558 and 954 - 558 == 396,
    'text_strict_counts': '82 certified' in flat and '885 certified' in flat and '967 refused' in flat and '164 refused' in flat,
    'text_803_all_centre': '803 geometry disagreements' in flat and 'all 803 are centre refusal' in flat,
    'text_less_conservative': 'less conservative geometry' in flat,
    'text_partial_progress': '24.125' in flat and '24.525' in flat and '1.089' in flat and '0.704' in flat,
    'text_coverage': '900/900' in flat and '0/900' in flat,
    'text_lookahead_error': '0.100570' in flat,
    'text_future_only_coords': all(s in compact for s in ['(-0.75,0,7.5)', '(0,0.75,7.5)', '(0.75,0,7.5)']),
    'text_containment': '0.321835' in flat and 'containment of the execution is false' in flat,
    'text_erosion_volume': '3.70%' in flat and '96.3%' in flat,
    'text_erosion_wording': 'The 396 historical refusals that become non-refusals do so under this specified erosion' in flat,
    'text_no_sensor_claim': 'could be resolved by a finer sensor' not in flat,
    'text_withdraws_old_claim': 'is withdrawn' in flat and 'The exact rule is strictly more conservative' not in flat,
    'text_scope': 'no independent takeoff guard is claimed' in flat,
    'text_full_state': 'All four resume frame 536' in flat and 'no earlier gate query exists' in flat,
    'denial_conjunction': 'Permit = 0' in flat and 'StopTestPassed = 1' in flat and 'CertifiedFallback = 0' in flat,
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
