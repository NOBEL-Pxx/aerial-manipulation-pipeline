"""Read the re-flight runs back: did each start from the recorded pose, and what did the stop do?

For every case the script reports, against the committed invisible-barrier run:
  pose reproduction at the trigger frame (mm, and speed error),
  the 15 s window verdict from the run's own summary,
  the minimum centre clearance to the box over the whole window,
  contact frames and peak normal force from the contact probe.

No number is taken from prose: every column is read out of the run directory.
"""
import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/state_refly_20261121'
REF = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'
BARRIER = np.array([7.529372469169174, -26.968663964602037, 8.0])
SCALE = np.array([5., 5., 8.])
WINDOW = 900


def box_distance(points):
    gap = np.maximum(np.abs(np.asarray(points, float) - BARRIER) - SCALE / 2., 0.)
    return np.linalg.norm(gap, axis=1)


def load(path):
    return json.loads(path.read_text(encoding='utf-8')) if path.exists() else None


def main():
    ref = np.load(REF / 'flight.npy')
    summary = dict(schema='state_refly_readback_v1',
                   reference=str(REF / 'flight.npy'), reference_frames=int(len(ref)),
                   window_frames=WINDOW, rows=[])
    for directory in sorted(p for p in OUT.iterdir()
                             if p.is_dir() and not p.name.startswith('_') and p.name != 'source'):
        case = load(directory / 'config.json') or {}
        case_meta = case.get('case', {})
        frame = int(case_meta.get('frame', -1))
        run = load(directory / 'summary.json')
        if run is None or frame < 0:
            summary['rows'].append(dict(name=directory.name, frame=frame, status='incomplete'))
            continue
        path = np.load(directory / 'flight.npy')
        stop = run.get('stop', {})
        refusal = stop.get('refusal') or {}
        repro = float(np.linalg.norm(path[frame] - ref[frame])) if frame < len(ref) and frame < len(path) else None
        window = stop.get('window') or stop.get('certified') or stop.get('timeout') or {}
        tail = path[frame:frame + WINDOW]
        clearance = box_distance(tail).min() if len(tail) else None
        probe = load(directory / 'contact_probe.json') or {}
        first = probe.get('first_contact_frame')
        row = dict(
            name=directory.name, arm=case_meta.get('arm'), frame=frame,
            pose_error_m=None if repro is None else round(repro, 4),
            speed_at_trigger_m_s=refusal.get('speed_m_s'),
            anchor=None if not refusal.get('position') else [round(v, 4) for v in refusal['position']],
            verdict=run.get('result'),
            window_s=window.get('window_s'),
            inside_at_end=window.get('inside_at_end'),
            entry_s=window.get('entry_s'),
            speed_end_m_s=window.get('speed_end_m_s'),
            anchor_error_end_m=window.get('anchor_error_end_m'),
            overshoot_m=stop.get('overshoot_m'),
            min_centre_clearance_window_m=None if clearance is None else round(float(clearance), 4),
            contact_events=probe.get('contact_events'),
            contact_frames=probe.get('unique_contact_poll_frames'),
            first_contact_frame=first,
            first_contact_offset_frames=None if first is None else int(first) - frame,
            peak_force_N=probe.get('max_net_force_L2_N'),
            duration_s=probe.get('contact_active_duration_s'),
            frames=int(len(path)),
        )
        summary['rows'].append(row)
        print(json.dumps(row, ensure_ascii=False))

    rows = [r for r in summary['rows'] if r.get('speed_at_trigger_m_s') is not None]
    if rows:
        summary['aggregate'] = dict(
            cases=len(rows),
            pose_error_max_m=max(r['pose_error_m'] for r in rows),
            with_contact=sum(1 for r in rows if (r.get('contact_events') or 0) > 0),
            without_contact=sum(1 for r in rows if (r.get('contact_events') or 0) == 0),
            inside_at_end=sum(1 for r in rows if r.get('inside_at_end')),
            min_clearance_m=min(r['min_centre_clearance_window_m'] for r in rows
                                if r.get('min_centre_clearance_window_m') is not None),
            peak_force_N=max((r.get('peak_force_N') or 0.) for r in rows),
        )
        print('aggregate:', json.dumps(summary['aggregate'], ensure_ascii=False))
    (OUT / 'readback.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding='utf-8')


if __name__ == '__main__':
    main()
