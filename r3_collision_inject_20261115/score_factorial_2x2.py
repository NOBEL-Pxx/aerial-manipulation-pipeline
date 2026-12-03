"""Score the four factorial arms.

Each arm re-flies the same visible approach with one of the four combinations
(corridor, ring). This collects, per arm: how many queries the gate answered,
where the first refusal happened (position, time, query index), where the vehicle
came to rest 15 s later, and whether any contact occurred.

Face distance is measured from the vehicle root to the barrier face plane y = -24.469,
and the surface gap subtracts the worst-case half extent 0.433 m used elsewhere in
the paper.
"""
import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
ARM = ROOT / 'results/factorial_2x2_20261120'
FACE_Y = -26.968663964602037 + 2.5
WORST_HALF = 0.4330

ARMS = {
    'walk_impl': ('walk', 'impl', 'Supercover corridor, implemented ring'),
    'sample_impl': ('sample', 'impl', 'sampled corridor, implemented ring'),
    'walk_doc': ('walk', 'doc', 'Supercover corridor, documented ring'),
    'sample_doc': ('sample', 'doc', 'sampled corridor, documented ring'),
}


def last_frame(path):
    rows = [json.loads(x) for x in path.read_text(encoding='utf-8').splitlines() if x.strip()]
    return rows[-1] if rows else None


def evidence_kinds(path):
    counts, queries = {}, []
    for line in path.read_text(encoding='utf-8').splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        kind = row.get('kind')
        counts[kind] = counts.get(kind, 0) + 1
        if kind == 'guarded_query':
            queries.append(row)
    return counts, queries


def one(name):
    directory = ARM / name
    summary = json.loads((directory / 'summary.json').read_text(encoding='utf-8'))
    probe = json.loads((directory / 'contact_probe.json').read_text(encoding='utf-8'))
    kinds, queries = evidence_kinds(directory / 'evidence.jsonl')
    stop = summary['stop']
    refusal = np.asarray(stop['refusal']['position'], float)
    window = stop.get('window') or {}
    frame = last_frame(directory / 'global_frames.jsonl')
    rest = np.asarray(frame['position'], float) if frame else refusal
    last_query = queries[-1] if queries else {}
    return {
        'arm': name,
        'corridor': ARMS[name][0],
        'ring': ARMS[name][1],
        'label': ARMS[name][2],
        'queries': len(queries),
        'refusal_query': last_query.get('sequence'),
        'refusal_sample': last_query.get('sample'),
        'ring_cells': last_query.get('total'),
        'ring_occupied': last_query.get('occupied'),
        'corridor_cells': last_query.get('corridor_total'),
        'refusal_t_s': window.get('entry_s'),
        'refusal_position': [round(float(v), 4) for v in refusal],
        'face_distance_m': round(float(refusal[1] - FACE_Y), 4),
        'surface_gap_m': round(float(refusal[1] - FACE_Y) - WORST_HALF, 4),
        'rest_position': [round(float(v), 4) for v in rest],
        'rest_face_distance_m': round(float(rest[1] - FACE_Y), 4),
        'brake_travel_m': round(float(np.linalg.norm(rest - refusal)), 4),
        'speed_end_m_s': window.get('speed_end_m_s'),
        'anchor_error_end_m': window.get('anchor_error_end_m'),
        'inside_at_end': window.get('inside_at_end'),
        'contact_events': probe.get('contact_events'),
        'contact_frames': probe.get('unique_contact_poll_frames'),
        'max_force_N': probe.get('max_net_force_N'),
        'min_center_clearance_m': round(float(summary.get('obstacle_min_center_clearance_m')), 4),
        'frames': frame['frame'] if frame else None,
        'elapsed_s': frame['time_s'] if frame else None,
    }


def main():
    rows = [one(name) for name in ARMS if (ARM / name / 'summary.json').exists()]
    (ARM / 'score.json').write_text(json.dumps(rows, indent=2), encoding='utf-8')
    keys = ['arm', 'corridor', 'ring', 'queries', 'refusal_query', 'refusal_sample',
            'ring_cells', 'ring_occupied', 'corridor_cells', 'refusal_t_s',
            'refusal_position', 'face_distance_m', 'surface_gap_m', 'rest_position',
            'rest_face_distance_m', 'brake_travel_m', 'speed_end_m_s',
            'anchor_error_end_m', 'inside_at_end', 'contact_events', 'contact_frames',
            'min_center_clearance_m']
    with (ARM / 'score.csv').open('w', encoding='utf-8', newline='') as handle:
        handle.write(','.join(keys) + '\n')
        for row in rows:
            handle.write(','.join(str(row[k]) for k in keys) + '\n')
    for row in rows:
        print(f"{row['arm']:12s} q={row['queries']:4d} t={row['refusal_t_s']} "
              f"face={row['face_distance_m']:.4f} gap={row['surface_gap_m']:.4f} "
              f"brake={row['brake_travel_m']:.4f} contact={row['contact_events']} "
              f"clear={row['min_center_clearance_m']:.4f}")
    if len(rows) >= 2:
        pairs = [('walk_impl', 'walk_doc'), ('sample_impl', 'sample_doc'),
                 ('walk_impl', 'sample_impl'), ('walk_doc', 'sample_doc')]
        byarm = {r['arm']: r for r in rows}
        print('\ndeltas (mm):')
        for a, b in pairs:
            if a in byarm and b in byarm:
                pa = np.asarray(byarm[a]['refusal_position'])
                pb = np.asarray(byarm[b]['refusal_position'])
                print(f'  {a} - {b}: {np.linalg.norm(pa - pb) * 1e3:7.1f}')


if __name__ == '__main__':
    main()
