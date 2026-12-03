"""Read the fixed-window stop runs and decide the stop at the pre-registered deadline.

Two independent readings are combined on purpose: the in-run summary block (written by
certify_stop while flying) and a post-hoc pass over the recorded frames. The verdict is
contact-free over the whole window and inside both bounds at its last frame. Nothing is
read at the frame the thresholds were met; that frame is reported as entry_s only.
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/fixed_window_stop_20261120'
OLD_GRID = ROOT / 'results/certified_stop_20261120'
OLD_ARMS = ROOT / 'results/v3_visible_causal_20261120'
EPS_V, EPS_P = .02, .05
SUSTAIN_S = 5.  # tail over which the state must stay inside the bounds


def frames(cell):
    path = cell / 'global_frames.jsonl'
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]


def norm(v):
    return sum(x * x for x in v) ** .5


def score(cell):
    summary = json.loads((cell / 'summary.json').read_text(encoding='utf-8'))
    window = summary.get('stop', {}).get('window')
    rows = [r for r in frames(cell) if r.get('phase') == 'certify_stop']
    entry = None if not window else window['entry_s']
    entry_frame = None if entry is None else int(round(entry * 60))
    tail = [r for r in rows if entry_frame is not None and r['frame'] >= rows[0]['frame'] + entry_frame]
    sustain = [r for r in rows if r['frame'] >= rows[-1]['frame'] - int(SUSTAIN_S * 60)]
    # contact_frames is a cumulative counter, so the window is judged against the value it
    # held at the window's first frame rather than by summing the field.
    base = int(rows[0].get('contact_frames') or 0) if rows else 0
    touched = [r['frame'] for r in rows if int(r.get('contact_frames') or 0) > base]
    contact = len(touched)
    contact_frames = touched
    speeds = [norm(r['velocity']) for r in rows]
    gap = [rows[-1]['position'][i] - rows[-1]['requested_ref'][i] for i in range(3)] if rows else None
    # Once the bounds are first met the body keeps settling; whether it leaves the box
    # again is measured per frame against the same two bounds, not inferred from the
    # drift figure.
    outside = [r['frame'] for r in tail
               if norm(r['velocity']) > EPS_V or norm([r['position'][i] - r['requested_ref'][i] for i in range(3)]) > EPS_P]
    result = dict(
        cell=cell.name, frames=len(rows),
        window_s=round(len(rows) / 60., 3),
        entry_s=None if entry is None else entry,
        end_speed_m_s=round(speeds[-1], 6) if speeds else None,
        end_error_m=round(norm(gap), 6) if gap else None,
        inside_at_end=bool(window and window['inside_at_end']),
        speed_margin_m_s=None if not speeds else round(EPS_V - speeds[-1], 6),
        error_margin_m=None if not gap else round(EPS_P - norm(gap), 6),
        window_contact_frames=contact,
        first_contact_offset_s=None if not contact_frames else round((contact_frames[0] - rows[0]['frame']) / 60., 3),
        post_entry_max_speed_m_s=None if not tail else round(max(norm(r['velocity']) for r in tail), 6),
        post_entry_max_drift_m=None if not tail else round(max(norm([r['position'][i] - tail[0]['position'][i] for i in range(3)]) for r in tail), 6),
        tail_max_speed_m_s=None if not sustain else round(max(norm(r['velocity']) for r in sustain), 6),
        tail_max_drift_m=None if not sustain else round(max(norm([r['position'][i] - sustain[0]['position'][i] for i in range(3)]) for r in sustain), 6),
        frames_outside_after_entry=len(outside),
        last_outside_s=None if not outside else round((outside[-1] - rows[0]['frame']) / 60., 3),
        max_anchor_error_after_entry_m=None if not tail else round(max(norm([r['position'][i] - r['requested_ref'][i] for i in range(3)]) for r in tail), 6),
        certified=bool(window and window['inside_at_end'] and contact == 0))
    old = OLD_GRID / cell.name / 'summary.json'
    if old.exists():
        o = json.loads(old.read_text(encoding='utf-8')).get('stop', {}).get('certified') or {}
        result['exit_on_eps_speed_m_s'] = o.get('speed_m_s')
        result['exit_on_eps_error_m'] = o.get('anchor_error_m')
        result['exit_on_eps_time_s'] = o.get('stop_time_s')
    return result


def main():
    cells = sorted(p for p in OUT.iterdir() if p.is_dir() and (p / 'summary.json').exists() and not p.name.startswith('arm'))
    rows = [score(c) for c in cells]
    arms = []
    for name in ('arm_visible_v2', 'arm_visible_v3'):
        if (OUT / name / 'summary.json').exists():
            arm = score(OUT / name)
            arm['arm'] = name
            old = OLD_ARMS / ('visible_v2_brake' if name.endswith('v2') else 'visible_v3_brake') / 'summary.json'
            if old.exists():
                o = json.loads(old.read_text(encoding='utf-8')).get('stop', {}).get('certified') or {}
                arm['exit_on_eps_speed_m_s'] = o.get('speed_m_s')
                arm['exit_on_eps_time_s'] = o.get('stop_time_s')
                arm['exit_on_eps_error_m'] = o.get('anchor_error_m')
            arms.append(arm)
    table = dict(protocol='fixed 15 s window, verdict at the last frame, entry time reported not used',
                 eps_v_m_s=EPS_V, eps_p_m=EPS_P, sustain_tail_s=SUSTAIN_S,
                 cells=rows, arms=arms,
                 summary=dict(cells=len(rows),
                              certified=sum(1 for r in rows if r['certified']),
                              inside_at_end=sum(1 for r in rows if r['inside_at_end']),
                              contact_free=sum(1 for r in rows if r['window_contact_frames'] == 0),
                              entry_time_min_s=None, entry_time_max_s=None))
    entries = [r['entry_s'] for r in rows if r['entry_s'] is not None]
    if entries:
        table['summary']['entry_time_min_s'] = min(entries)
        table['summary']['entry_time_max_s'] = max(entries)
    (OUT / 'table.json').write_text(json.dumps(table, indent=2, ensure_ascii=False), encoding='utf-8')
    cols = ['cell', 'frames', 'entry_s', 'end_speed_m_s', 'speed_margin_m_s', 'end_error_m',
            'window_contact_frames', 'post_entry_max_speed_m_s', 'tail_max_drift_m',
            'inside_at_end', 'certified', 'exit_on_eps_speed_m_s']
    lines = [','.join(cols)] + [','.join(str(r.get(c)) for c in cols) for r in rows]
    for a in arms:
        lines.append(','.join(str(a.get(c)) for c in cols))
    (OUT / 'table.csv').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(json.dumps(table['summary'], indent=1))
    for r in rows:
        print(f"{r['cell']:>14} entry {r['entry_s']} end {r['end_speed_m_s']:.6f} err {r['end_error_m']:.6f} "
              f"ct {r['window_contact_frames']:>3} cert {r['certified']} old {r['exit_on_eps_speed_m_s']}")
    for a in arms:
        print(f"{a['arm']:>14} entry {a['entry_s']} end {a['end_speed_m_s']:.6f} err {a['end_error_m']:.6f} "
              f"ct {a['window_contact_frames']:>3} cert {a['certified']} old {a['exit_on_eps_speed_m_s']}")


if __name__ == '__main__':
    main()
