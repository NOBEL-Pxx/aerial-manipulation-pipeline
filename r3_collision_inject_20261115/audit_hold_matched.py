"""Speed-matched no-hold baseline for the protective hold.

For each one-step hold, choose the non-hold transition in the same run whose
pre-step speed is closest to the hold's pre-step speed (window +/- 3 frames
around any hold excluded).  This is a matched observational control, not a
counterfactual replay: no second physics rollout with the hold removed exists in
the record.  It answers a narrower question than the reviewer's matched
ablation: how large is the hold step's deceleration relative to ordinary
one-step changes at the same speed.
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
    hold_idx = sorted({int(e['sample']) - 1 for e in timeline})
    blocked = set()
    for i in hold_idx:
        for d in range(-3, 4):
            blocked.add(i + d)

    # Ordinary one-step transitions, indexed by their pre-step speed.
    ordinary = []
    for gi in range(len(frames) - 1):
        if gi in blocked:
            continue
        vb = float(np.linalg.norm(frames[gi]['velocity']))
        va = float(np.linalg.norm(frames[gi + 1]['velocity']))
        ordinary.append((vb, vb - va, gi))
    ord_speed = np.array([o[0] for o in ordinary])
    ord_drop = np.array([o[1] for o in ordinary])

    rows = []
    for e in timeline:
        gi = int(e['sample']) - 1
        if gi < 1 or gi + 1 >= len(frames):
            continue
        vb = float(np.linalg.norm(frames[gi]['velocity']))
        va = float(np.linalg.norm(frames[gi + 1]['velocity']))
        hold_drop = vb - va
        k = int(np.argmin(np.abs(ord_speed - vb)))
        rows.append(dict(sample=int(e['sample']), before_speed_m_s=vb,
                         hold_drop_m_s=hold_drop,
                         matched_speed_m_s=float(ord_speed[k]),
                         matched_nohold_drop_m_s=float(ord_drop[k]),
                         matched_index=ordinary[k][2],
                         hold_minus_matched_m_s=hold_drop - float(ord_drop[k])))

    h = np.array([r['hold_drop_m_s'] for r in rows])
    n = np.array([r['matched_nohold_drop_m_s'] for r in rows])
    d = h - n
    result = dict(
        schema='protective_hold_matched_baseline_v1',
        note=('speed-matched ordinary transition from the same run, +/-3 frames '
              'around every hold excluded; observational, not a no-hold replay'),
        n=len(rows),
        speed_match_abs_p50_m_s=round(float(np.median(
            [abs(r['matched_speed_m_s'] - r['before_speed_m_s']) for r in rows])), 6),
        speed_match_abs_max_m_s=round(float(max(
            abs(r['matched_speed_m_s'] - r['before_speed_m_s']) for r in rows)), 6),
        hold_drop_p50_m_s=round(float(np.median(h)), 6),
        nohold_drop_p50_m_s=round(float(np.median(n)), 6),
        nohold_drop_min_m_s=round(float(n.min()), 6),
        nohold_drop_max_m_s=round(float(n.max()), 6),
        hold_minus_nohold_p50_m_s=round(float(np.median(d)), 6),
        hold_minus_nohold_min_m_s=round(float(d.min()), 6),
        hold_minus_nohold_max_m_s=round(float(d.max()), 6),
        hold_more_negative_fraction=round(float((d > 0).mean()), 6),
        rows=rows,
    )
    (OUT / 'matched_nohold.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    print(json.dumps({k: v for k, v in result.items() if k != 'rows'}, indent=1))


if __name__ == '__main__':
    main()
