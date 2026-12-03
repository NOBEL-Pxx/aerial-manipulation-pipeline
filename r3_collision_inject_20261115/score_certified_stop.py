"""Per-cell report for the certified-stop grid, with the attitude channel.

Reads a completed run directory: summary.json (stop event), global_frames.jsonl
(position, velocity, quaternion, euler) and the contact probe. Emits one row per
cell plus a CSV and a table in LaTeX rows, so the paper table is generated from the
log rather than typed.
"""
import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/certified_stop_20261120'
BARRIER = np.asarray([7.529372469169174, -26.968663964602037, 8.0])
BARRIER_SCALE = np.asarray([5., 5., 8.])
APPR = {.35: .337, .70: .674, 1.: .798}


def box_dist(point):
    half = BARRIER_SCALE / 2
    d = np.maximum(np.abs(point - BARRIER) - half, 0.)
    return float(np.linalg.norm(d))


def cell_rows(directory):
    summary = json.loads((directory / 'summary.json').read_text(encoding='utf-8'))
    frames = [json.loads(line) for line in
              (directory / 'global_frames.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
    stop = summary.get('stop') or {}
    refusal = stop.get('refusal')
    marker = None
    for index, frame in enumerate(frames):
        if frame.get('phase') in ('certify_stop', 'stop_entered'):
            marker = index
            break
    if marker is None:
        for index, frame in enumerate(frames):
            if frame.get('phase') == 'post_halt_settle':
                marker = index
                break
    start_index = max(0, (marker - 1) if marker else 0)
    window = frames[start_index:]
    if not window:
        return None
    distances = [box_dist(np.asarray(f['position'])) for f in window]
    closest = int(np.argmin(distances))
    roll = [abs(f['euler_deg'][0]) for f in window if 'euler_deg' in f]
    pitch = [abs(f['euler_deg'][1]) for f in window if 'euler_deg' in f]
    contact = [int(f['contact_frames']) for f in window]
    first_contact = next((f['frame'] for f in window if f['contact_frames'] > 0), None)
    probe = None
    for candidate in directory.glob('contact_probe*.json'):
        probe = json.loads(candidate.read_text(encoding='utf-8'))
        break
    return dict(
        cell=directory.name,
        result=summary.get('result'),
        refusal_frame=window[0]['frame'],
        refusal_speed_m_s=(round(float(stop['refusal']['speed_m_s']), 4)
                           if stop.get('refusal') else None),
        stop_frame=(stop.get('certified') or stop.get('timeout') or {}).get('frame'),
        certified=bool(stop.get('certified')),
        timed_out=bool(stop.get('timeout')),
        stop_time_s=(stop.get('certified') or stop.get('timeout') or {}).get('stop_time_s'),
        final_speed_m_s=(stop.get('certified') or stop.get('timeout') or {}).get('speed_m_s'),
        final_anchor_error_m=(stop.get('certified') or stop.get('timeout') or {}).get('anchor_error_m'),
        overshoot_m=round(float(stop.get('overshoot_m', 0.)), 4) if stop.get('overshoot_m') is not None else None,
        min_center_clearance_m=round(float(summary.get('obstacle_min_center_clearance_m', float('nan'))), 4),
        surface_gap_m=round(distances[closest], 4),
        first_contact_frame=first_contact,
        contact_frames_end=int(contact[-1]) if contact else 0,
        contact_frames_in_window=int(contact[-1] - contact[0]) if len(contact) > 1 else 0,
        peak_force_n=(probe or {}).get('max_force'),
        max_abs_roll_deg=round(max(roll), 3) if roll else None,
        max_abs_pitch_deg=round(max(pitch), 3) if pitch else None,
        roll_at_closest_deg=round(abs(window[closest]['euler_deg'][0]), 3)
        if 'euler_deg' in window[closest] else None,
        pitch_at_closest_deg=round(abs(window[closest]['euler_deg'][1]), 3)
        if 'euler_deg' in window[closest] else None,
        frames_logged=len(frames))


def main():
    rows = []
    for directory in sorted(OUT.iterdir()):
        if not directory.is_dir() or directory.name == 'source':
            continue
        if not (directory / 'summary.json').exists():
            continue
        row = cell_rows(directory)
        if row:
            rows.append(row)
    (OUT / 'table.json').write_text(json.dumps(rows, indent=1), encoding='utf-8')
    header = ['cell', 'result', 'v_ref', 'stop_t', 'cert', 'eps_v', 'eps_p', 'over',
              'gap', 'cf_first', 'cf', 'F', 'roll', 'pitch', 'roll_c', 'pitch_c']
    lines = [','.join(header)]
    for r in rows:
        lines.append(','.join(str(x) for x in [
            r['cell'], r['result'], r['refusal_speed_m_s'], r['stop_time_s'], r['certified'],
            r['final_speed_m_s'], r['final_anchor_error_m'], r['overshoot_m'],
            r['surface_gap_m'], r['first_contact_frame'], r['contact_frames_end'],
            r['peak_force_n'], r['max_abs_roll_deg'], r['max_abs_pitch_deg'],
            r['roll_at_closest_deg'], r['pitch_at_closest_deg']]))
    (OUT / 'table.csv').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    certified = sum(1 for r in rows if r['certified'])
    print(f'cells={len(rows)} certified={certified} timed_out={sum(1 for r in rows if r["timed_out"])}')
    for r in rows:
        print(f"{r['cell']:14s} {str(r['result']):16s} v={r['refusal_speed_m_s']} "
              f"t={r['stop_time_s']} cert={r['certified']} speed_end={r['final_speed_m_s']} "
              f"err={r['final_anchor_error_m']} over={r['overshoot_m']} gap={r['surface_gap_m']} "
              f"cf={r['contact_frames_end']} roll={r['max_abs_roll_deg']} pitch={r['max_abs_pitch_deg']}")


if __name__ == '__main__':
    main()
