"""Apply the pre-registered calibration rule and re-evaluate the held-out stop runs.

Two outputs:
  1. eps_recalibration.json --- the calibration residuals, the bounds the rule produces, and
     the arithmetic that produced them.
  2. validation.json --- the fifteen cells and two arms re-read under the new bounds. Their
     frames were recorded before the calibration set existed, so this is an out-of-sample
     application of a threshold, not a fit.
"""
import json, math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CAL = ROOT / 'results/eps_calibration_20261120'
VAL = ROOT / 'results/fixed_window_stop_20261120'
OUT = ROOT / 'results/eps_recalibration_20261120'
OLD = dict(eps_v=.02, eps_p=.05)


def frames(cell):
    path = cell / 'global_frames.jsonl'
    if not path.exists():
        return []
    return [json.loads(x) for x in path.read_text(encoding='utf-8').splitlines() if x.strip()]


def norm(v):
    return sum(x * x for x in v) ** .5


def window_rows(cell):
    return [r for r in frames(cell) if r.get('phase') == 'certify_stop']


def residuals(cell):
    rows = window_rows(cell)
    if not rows:
        return None
    base = int(rows[0].get('contact_frames') or 0)
    last = rows[-1]
    gap = [last['position'][i] - last['requested_ref'][i] for i in range(3)]
    return dict(frames=len(rows), window_s=round(len(rows) / 60., 3),
                end_speed_m_s=norm(last['velocity']),
                end_error_m=norm(gap),
                contact_frames=sum(1 for r in rows if int(r.get('contact_frames') or 0) > base))


def judge(cell, eps_v, eps_p):
    """Entry is reported, never used to exit: the verdict is at the last frame."""
    rows = window_rows(cell)
    if not rows:
        return None
    base = int(rows[0].get('contact_frames') or 0)
    speeds = [norm(r['velocity']) for r in rows]
    errors = [norm([r['position'][i] - r['requested_ref'][i] for i in range(3)]) for r in rows]
    entry = next((i for i, (s, e) in enumerate(zip(speeds, errors))
                  if s <= eps_v and e <= eps_p), None)
    inside_end = speeds[-1] <= eps_v and errors[-1] <= eps_p
    contact = sum(1 for r in rows if int(r.get('contact_frames') or 0) > base)
    outside_after = 0
    if entry is not None:
        outside_after = sum(1 for s, e in zip(speeds[entry:], errors[entry:])
                            if s > eps_v or e > eps_p)
    return dict(cell=cell.name, entry_s=None if entry is None else round(entry / 60., 3),
                end_speed_m_s=round(speeds[-1], 6), end_error_m=round(errors[-1], 6),
                speed_margin_m_s=round(eps_v - speeds[-1], 6),
                error_margin_m=round(eps_p - errors[-1], 6),
                inside_at_end=inside_end, contact_frames=contact,
                frames_outside_after_entry=outside_after,
                certified=bool(inside_end and contact == 0))


def main():
    OUT.mkdir(exist_ok=True)
    cells = sorted(p for p in CAL.iterdir() if p.is_dir() and (p / 'summary.json').exists())
    cal = []
    for c in cells:
        r = residuals(c)
        if r:
            cal.append(dict(cell=c.name, **{k: (round(v, 6) if isinstance(v, float) else v)
                                            for k, v in r.items()}))
    if not cal:
        print('no calibration runs yet'); return
    max_v = max(r['end_speed_m_s'] for r in cal)
    max_p = max(r['end_error_m'] for r in cal)
    eps_v = min(math.ceil(2. * max_v * 1e3) / 1e3, OLD['eps_v'])
    eps_p = min(math.ceil(2. * max_p * 1e3 + 1.) / 1e3, OLD['eps_p'])
    contaminated = [r['cell'] for r in cal if r['contact_frames']]
    report = dict(
        schema='eps_recalibration_v1',
        calibration=dict(cells=cal, max_residual_speed_m_s=round(max_v, 6),
                         max_anchor_error_m=round(max_p, 6),
                         contact_contaminated=contaminated),
        rule='eps_v = ceil(2*max residual speed, 1 mm/s); eps_p = ceil(2*max anchor error + 1 mm, 1 mm)',
        adopted=dict(eps_v_m_s=eps_v, eps_p_m=eps_p,
                     eps_v_mm_s=round(eps_v * 1e3, 1), eps_p_mm=round(eps_p * 1e3, 1)),
        previous=dict(eps_v_m_s=OLD['eps_v'], eps_p_m=OLD['eps_p'],
                      eps_v_mm_s=20.0, eps_p_mm=50.0),
        note='the bound is never loosened: the min() against the value already in use caps it')
    (OUT / 'calibration.json').write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')

    rows, arms = [], []
    for p in sorted(VAL.iterdir()):
        if not p.is_dir() or not (p / 'summary.json').exists():
            continue
        j = judge(p, eps_v, eps_p)
        if j is None:
            continue
        if p.name.startswith('arm'):
            arms.append(j)
        else:
            rows.append(j)
    summary = dict(cells=len(rows), arms=len(arms),
                   certified=sum(r['certified'] for r in rows),
                   inside_at_end=sum(r['inside_at_end'] for r in rows),
                   contact_free=sum(r['contact_frames'] == 0 for r in rows),
                   arms_certified=sum(a['certified'] for a in arms),
                   min_speed_margin_m_s=min(r['speed_margin_m_s'] for r in rows),
                   min_error_margin_m=min(r['error_margin_m'] for r in rows),
                   worst_speed_utilisation=max(r['end_speed_m_s'] / eps_v for r in rows),
                   worst_error_utilisation=max(r['end_error_m'] / eps_p for r in rows),
                   entry_min_s=min(r['entry_s'] for r in rows if r['entry_s'] is not None),
                   entry_max_s=max(r['entry_s'] for r in rows if r['entry_s'] is not None),
                   outside_after_entry=sum(r['frames_outside_after_entry'] for r in rows))
    validation = dict(protocol='fixed 15 s window, bounds from eps_calibration_20261120, '
                              'runs recorded before calibration existed',
                      eps_v_m_s=eps_v, eps_p_m=eps_p, cells=rows, arms=arms, summary=summary)
    (OUT / 'validation.json').write_text(json.dumps(validation, indent=2, ensure_ascii=False), encoding='utf-8')
    print(json.dumps(report['adopted'], indent=1))
    print(json.dumps(summary, indent=1))
    for r in rows:
        print(f"{r['cell']:>14} entry {str(r['entry_s']):>6} end {r['end_speed_m_s']*1e3:7.3f} mm/s "
              f"err {r['end_error_m']*1e3:7.3f} mm ct {r['contact_frames']:>3} "
              f"out {r['frames_outside_after_entry']:>2} cert {r['certified']}")
    for a in arms:
        print(f"{a['cell']:>14} entry {str(a['entry_s']):>6} end {a['end_speed_m_s']*1e3:7.3f} mm/s "
              f"err {a['end_error_m']*1e3:7.3f} mm ct {a['contact_frames']:>3} cert {a['certified']}")


if __name__ == '__main__':
    main()
