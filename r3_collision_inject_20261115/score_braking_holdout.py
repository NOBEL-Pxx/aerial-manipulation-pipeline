"""Score the held-out cells against their pre-registered predictions."""
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/braking_boundary_holdout_20261120'
BOX_C = np.array([7.529372469169174, -26.968663964602037, 8.])
BOX_L = np.array([2.5, 2.5, 4.])


def main():
    protocol = json.loads((OUT / 'PREREG.json').read_text(encoding='utf-8'))
    preds = {p['case']: p for p in protocol['predictions']}
    scores = []
    for speed, distance in protocol['cases']:
        name = f'v{speed:.2f}_d{distance:.2f}'
        d = OUT / name
        if not (d / 'global_frames.jsonl').exists():
            continue
        rows = [json.loads(x) for x in (d / 'global_frames.jsonl').read_text(encoding='utf-8').splitlines()]
        probe = json.loads((d / 'contact_probe.json').read_text(encoding='utf-8'))
        events = [json.loads(x) for x in (d / 'evidence.jsonl').read_text(encoding='utf-8').splitlines()]
        triggers = [e for e in events if e['kind'] == 'audit_refusal_trigger']
        assert len(triggers) == 1
        trigger = triggers[0]
        i = next(i for i, r in enumerate(rows) if r['guard_wait'] > 0)
        h = next(i for i, r in enumerate(rows) if r['phase'] == 'post_halt_settle')
        anchor = np.asarray(rows[i]['requested_ref'])
        last = rows[-1]
        assert len(rows) == probe['polled_frames'] and len(rows) - h == 300
        assert all(b['frame'] == a['frame'] + 1 for a, b in zip(rows, rows[1:]))
        assert all(np.array_equal(np.array(r['requested_ref']), anchor) for r in rows[i:])
        positions = np.array([r['position'] for r in rows])
        lo, hi = BOX_C - BOX_L, BOX_C + BOX_L
        ds = np.linalg.norm(np.maximum(np.maximum(lo - positions, positions - hi), 0), axis=1)
        tp = np.array(trigger['position'])
        normal = tp - np.clip(tp, lo, hi)
        normal /= max(np.linalg.norm(normal), 1e-12)
        approach = float(-np.dot(trigger['velocity'], normal))
        increments = np.diff([0] + [r['contact_frames'] for r in rows])
        error = float(np.linalg.norm(np.array(last['position']) - anchor))
        final_speed = float(np.linalg.norm(last['velocity']))
        rows_out = dict(case=name, reference_speed_m_s=speed, commanded_distance_m=distance,
                        actual_refusal_center_m=trigger['actual_center_m'],
                        actual_approach_speed_m_s=approach,
                        task_contacts=int(increments[:h].sum()), post_halt_contacts=int(increments[h:].sum()),
                        full_contacts=probe['unique_contact_poll_frames'], min_center_m=float(ds.min()),
                        final_anchor_error_m=error, final_speed_m_s=final_speed,
                        passed=probe['unique_contact_poll_frames'] == 0 and error <= .05 and final_speed <= .02)
        assert rows_out['task_contacts'] + rows_out['post_halt_contacts'] == rows_out['full_contacts']
        pred = preds[name]
        law_thr = pred['r_body'] + 0.467 * approach + approach ** 2 / (2 * 2.85) if 'r_body' in pred else \
            protocol['law']['r_body'] + protocol['law']['tau'] * approach + approach ** 2 / (2 * protocol['law']['a'])
        predicted = 'contact' if rows_out['actual_refusal_center_m'] < law_thr else 'clear'
        observed = 'contact' if rows_out['full_contacts'] > 0 else 'clear'
        rows_out.update(law_threshold_at_measured_m=round(float(law_thr), 4),
                        pre_registered_prediction=pred['prediction'], prediction_from_measured=predicted,
                        observed=observed, law_hit=predicted == observed)
        scores.append(rows_out)
        print(f"{name:12s} v={approach:.3f} d={trigger['actual_center_m']:.3f} thr={law_thr:.3f} "
              f"pred(commanded)={pred['prediction']:7s} pred(measured)={predicted:7s} "
              f"obs={observed:7s} contacts={rows_out['full_contacts']:3d} "
              f"err={error:.3f} v_end={final_speed:.4f} pass={rows_out['passed']}")
    (OUT / 'score.json').write_text(json.dumps(scores, indent=2))
    hits = sum(r['law_hit'] for r in scores)
    pre_hits = sum(r['pre_registered_prediction'] == r['observed'] for r in scores)
    print(f'law reproduces outcome {hits}/{len(scores)}; pre-registered (commanded) prediction {pre_hits}/{len(scores)}')


if __name__ == '__main__':
    main()
