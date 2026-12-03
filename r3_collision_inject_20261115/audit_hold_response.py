"""Measure the physical response of the one-step protective hold.

The stop-and-scan controller writes a hold reference and advances one physics
step before blocking depth capture. This script pairs the recorded pre-hold
state with the state returned by that step and reports speed change and
displacement. It deliberately does not extrapolate the one-step response into
a stopping distance.
"""
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
RUN = ROOT / 'results' / 'r29_20261121' / 'visible_occupied_safe_scan'
OUT = ROOT / 'results' / 'hold_response_r30'


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    timeline = json.loads((RUN / 'timing.json').read_text())['scan_timeline']
    frames = [json.loads(x) for x in (RUN / 'global_frames.jsonl').read_text().splitlines()]
    rows = []
    for e in timeline:
        sample = int(e['sample'])
        # global_frames.jsonl is offset by one relative to flight.npy in this run.
        gi = sample - 1
        if gi < 1 or gi + 1 >= len(frames):
            continue
        before, after = frames[gi], frames[gi + 1]
        prior = frames[gi - 1]
        vb = float(np.linalg.norm(before['velocity']))
        va = float(np.linalg.norm(after['velocity']))
        vp = float(np.linalg.norm(prior['velocity']))
        dp = float(np.linalg.norm(np.asarray(after['position']) - np.asarray(before['position'])))
        rows.append(dict(sample=sample, before_speed_m_s=vb, after_speed_m_s=va,
                         speed_drop_m_s=vb - va,
                         prior_step_speed_change_m_s=vb - vp,
                         hold_minus_prior_drop_m_s=(vb - va) - (vb - vp),
                         displacement_m=dp,
                         physics_return_ms=e['decision_to_physics_return_ms']))
    r = np.asarray([[x['before_speed_m_s'], x['after_speed_m_s'],
                     x['speed_drop_m_s'], x['displacement_m'],
                     x['prior_step_speed_change_m_s'],
                     x['hold_minus_prior_drop_m_s']] for x in rows])
    result = dict(
        schema='protective_hold_response_v2',
        note=('one 60 Hz physics step after the hold reference is written; '
              'the prior step is an adjacent unheld baseline, not a matched no-hold replay'),
        n=len(rows),
        before_speed_p50_m_s=round(float(np.percentile(r[:, 0], 50)), 6),
        before_speed_max_m_s=round(float(r[:, 0].max()), 6),
        after_speed_p50_m_s=round(float(np.percentile(r[:, 1], 50)), 6),
        after_speed_max_m_s=round(float(r[:, 1].max()), 6),
        speed_drop_p50_m_s=round(float(np.percentile(r[:, 2], 50)), 6),
        speed_drop_min_m_s=round(float(r[:, 2].min()), 6),
        speed_drop_max_m_s=round(float(r[:, 2].max()), 6),
        prior_step_change_p50_m_s=round(float(np.percentile(r[:, 4], 50)), 6),
        prior_step_change_min_m_s=round(float(r[:, 4].min()), 6),
        prior_step_change_max_m_s=round(float(r[:, 4].max()), 6),
        hold_minus_prior_p50_m_s=round(float(np.percentile(r[:, 5], 50)), 6),
        hold_minus_prior_min_m_s=round(float(r[:, 5].min()), 6),
        hold_minus_prior_max_m_s=round(float(r[:, 5].max()), 6),
        slowed_all=bool(np.all(r[:, 2] > 0)),
        more_negative_than_prior_all=bool(np.all(r[:, 5] > 0)),
        displacement_p50_m=round(float(np.percentile(r[:, 3], 50)), 6),
        displacement_max_m=round(float(r[:, 3].max()), 6),
        physics_return_over_budget=int(sum(x['physics_return_ms'] > 16.6666666667
                                            for x in rows)),
        rows=rows)
    (OUT / 'summary.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    print(json.dumps({k: v for k, v in result.items() if k != 'rows'}, indent=1))


if __name__ == '__main__':
    main()
