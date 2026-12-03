"""One row per cell for the 15-cell grid: measured refusal, law, outcome, end state.

Sources are the two pre-registered score files (9-cell fit run + 6-cell holdout run).
Fields that only exist in the newer runs (attitude, brake-mode stop time) stay empty
here and are filled by score_certified_stop.py when the brake grid finishes.
"""
import json
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
R9 = ROOT / 'results/braking_boundary_20261120/score.json'
R6 = ROOT / 'results/braking_boundary_holdout_20261120/score.json'
OUT = ROOT / 'results/braking_boundary_15cells_20261120'
EPS_V, EPS_P = .02, .05


def row(record, group):
    v = record.get('actual_approach_speed_m_s')
    thr = record.get('law_threshold_at_measured_m')
    if thr is None:
        thr = .2505 + .467 * v + v * v / (2 * 2.85)
    d = record.get('actual_refusal_center_m')
    return dict(
        group=group,
        cell=record['case'],
        reference_speed_m_s=record.get('reference_speed_m_s'),
        approach_speed_m_s=round(v, 4) if v else None,
        refusal_center_m=round(d, 4) if d else None,
        law_threshold_m=round(thr, 4),
        margin_mm=round((d - thr) * 1e3, 1) if d else None,
        min_center_m=round(record['min_center_m'], 4),
        surface_gap_m=round(record['min_center_m'] - .2505, 4),
        task_contacts=record.get('task_contacts'),
        post_halt_contacts=record.get('post_halt_contacts'),
        full_contacts=record.get('full_contacts'),
        final_speed_m_s=round(record['final_speed_m_s'], 4),
        final_anchor_error_m=round(record['final_anchor_error_m'], 4),
        end_state_within_eps=bool(record['final_speed_m_s'] <= EPS_V
                                  and record['final_anchor_error_m'] <= EPS_P),
        contact_free=bool(record.get('full_contacts', 1) == 0),
        predicted=record.get('pre_registered_prediction'),
        passed=record.get('passed'))


def main():
    OUT.mkdir(exist_ok=True)
    rows = [row(r, 'fit9') for r in json.loads(R9.read_text(encoding='utf-8'))]
    rows += [row(r, 'hold6') for r in json.loads(R6.read_text(encoding='utf-8'))]
    (OUT / 'table.json').write_text(json.dumps(rows, indent=1), encoding='utf-8')
    head = ['cell', 'v_appr', 'd_ref', 'thr', 'margin_mm', 'min_center', 'gap',
            'cf_task', 'cf_post', 'cf_full', 'v_end', 'err_end', 'eps', 'contactfree']
    lines = [','.join(head)]
    for r in rows:
        lines.append(','.join(str(x) for x in [
            r['cell'], r['approach_speed_m_s'], r['refusal_center_m'], r['law_threshold_m'],
            r['margin_mm'], r['min_center_m'], r['surface_gap_m'], r['task_contacts'],
            r['post_halt_contacts'], r['full_contacts'], r['final_speed_m_s'],
            r['final_anchor_error_m'], r['end_state_within_eps'], r['contact_free']]))
    (OUT / 'table.csv').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    within = sum(r['end_state_within_eps'] for r in rows)
    free = sum(r['contact_free'] for r in rows)
    both = sum(r['end_state_within_eps'] and r['contact_free'] for r in rows)
    print(f'cells={len(rows)} end_state_within_eps={within} contact_free={free} '
          f'certified(contact-free && within eps)={both}')
    for r in rows:
        print(f"{r['cell']:13s} v={r['approach_speed_m_s']} d={r['refusal_center_m']} "
              f"thr={r['law_threshold_m']} gap={r['surface_gap_m']:+.4f} "
              f"cf={r['full_contacts']} vend={r['final_speed_m_s']} "
              f"err={r['final_anchor_error_m']} eps={r['end_state_within_eps']}")


if __name__ == '__main__':
    main()
