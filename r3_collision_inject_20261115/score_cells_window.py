"""Certification read of the 15 cells, on a window fixed at the refusal instant.

Definition 2 needs a window that contains the settling phase and does not move after
the result is seen. The pre-registered runs already used one: refusal at the injected
distance, a 3.0 s hold, then 300 settling frames. This reads that window out of the
per-frame logs and applies the pre-registered 20 mm/s and 50 mm bounds:

    certified  :=  |v at window end| <= 0.02  and  |p_end - p_refusal| <= 0.05
                   and  no contact poll frame anywhere in the window

Nothing here is a new run; it is the same fifteen logs read over the interval the
definition requires rather than over the mission's own horizon.
"""
import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
DIRS = [ROOT / 'results/braking_boundary_20261120', ROOT / 'results/braking_boundary_holdout_20261120']
OUT = ROOT / 'results/certified_window_15cells_20261120'
EPS_V, EPS_P = .02, .05


def read_cell(directory):
    frames = [json.loads(line) for line in
              (directory / 'global_frames.jsonl').read_text(encoding='utf-8').splitlines()
              if line.strip()]
    start = next(i for i, f in enumerate(frames) if f.get('guard_wait', 0) >= 1)
    # The pre-registered anchor in score_braking_*.py is the reference requested at the
    # first guarded frame (pre-delay), which the frozen setpoint holds constant after.
    anchored = np.asarray(frames[start]['requested_ref'], float)
    window = frames[start:]
    speeds = [float(np.linalg.norm(f['velocity'])) for f in window]
    errors = [float(np.linalg.norm(np.asarray(f['position'], float) - anchored)) for f in window]
    contacts = [f['contact_frames'] for f in window]
    first_contact = next((f['frame'] for f in window if f['contact_frames'] > 0), None)
    contact_in_window = sum(1 for a, b in zip(contacts, contacts[1:]) if b > a)
    return dict(
        cell=directory.name,
        refusal_frame=window[0]['frame'],
        refusal_speed_m_s=round(speeds[0], 4),
        window_frames=len(window),
        window_s=round((window[-1]['frame'] - window[0]['frame']) / 60., 3),
        end_speed_m_s=round(speeds[-1], 4),
        end_anchor_error_m=round(errors[-1], 4),
        max_anchor_error_m=round(max(errors), 4),
        overshoot_frame_gap=round(max(errors) - errors[-1], 4),
        first_contact_frame=first_contact,
        contact_frames_in_window=contact_in_window,
        peak_speed_m_s=round(max(speeds), 4),
        within_eps=bool(speeds[-1] <= EPS_V and errors[-1] <= EPS_P),
        contact_free=bool(contact_in_window == 0),
        certified=bool(speeds[-1] <= EPS_V and errors[-1] <= EPS_P and contact_in_window == 0))


def main():
    OUT.mkdir(exist_ok=True)
    rows = []
    for base in DIRS:
        for directory in sorted(base.iterdir()):
            name = directory.name
            # grid cells are named v<speed>_d<distance>; a stray visual_* copy is not a cell
            if (directory.is_dir() and (directory / 'global_frames.jsonl').exists()
                    and len(name) > 3 and name[0] == 'v' and name[2] == '.'):
                rows.append(read_cell(directory))
    (OUT / 'table.json').write_text(json.dumps(rows, indent=1), encoding='utf-8')
    lines = ['cell,refusal_frame,v_ref,window_s,v_end,err_end,max_err,cf_in_window,certified']
    for r in rows:
        lines.append(','.join(str(x) for x in [
            r['cell'], r['refusal_frame'], r['refusal_speed_m_s'], r['window_s'],
            r['end_speed_m_s'], r['end_anchor_error_m'], r['max_anchor_error_m'],
            r['contact_frames_in_window'], r['certified']]))
    (OUT / 'table.csv').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(f"cells={len(rows)} within_eps={sum(r['within_eps'] for r in rows)} "
          f"contact_free={sum(r['contact_free'] for r in rows)} "
          f"certified={sum(r['certified'] for r in rows)}")
    for r in rows:
        print(f"{r['cell']:13s} f={r['refusal_frame']} v={r['refusal_speed_m_s']} "
              f"W={r['window_s']}s vend={r['end_speed_m_s']} err={r['end_anchor_error_m']} "
              f"maxerr={r['max_anchor_error_m']} cfin={r['contact_frames_in_window']} "
              f"cert={r['certified']}")


if __name__ == '__main__':
    main()

