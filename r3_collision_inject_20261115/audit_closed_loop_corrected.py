"""Read back only the corrected v2 closed-loop flights (full 15 s stop windows)."""
import json
import os
from pathlib import Path

import numpy as np

ROOT = Path(os.environ.get('PHYSICAL_AI_ROOT', r'C:\Users\Administrator\Documents\ChatGPT\青苗计划'))
OUT = ROOT / 'results/closed_loop_20261121'
BARRIER = np.array([7.529372469169174, -26.968663964602037, 8.0])
SCALE = np.array([5., 5., 8.])


def box_distance(points):
    points = np.asarray(points, float)
    gap = np.maximum(np.abs(points - BARRIER) - SCALE / 2., 0.)
    return np.linalg.norm(gap, axis=1)


def load(path):
    return json.loads(path.read_text(encoding='utf-8')) if path.exists() else None


def checks_of(path):
    if not path.exists():
        return []
    with path.open(encoding='utf-8') as stream:
        return [row for row in map(json.loads, stream) if row.get('kind') == 'prospective_check']


def main():
    summary = dict(schema='closed_loop_readback_v3_corrected', arms=[])
    for directory in sorted(p for p in OUT.iterdir() if p.is_dir() and p.name.endswith('_w15')):
        run = load(directory / 'summary.json')
        if run is None:
            summary['arms'].append(dict(name=directory.name, status='incomplete'))
            continue
        cfg = load(directory / 'config.json')['case']
        timing = (load(directory / 'timing.json') or {}).get('stats')
        probe = load(directory / 'contact_probe.json') or {}
        checks = checks_of(directory / 'evidence.jsonl')
        path = np.load(directory / 'flight.npy')
        gaps = box_distance(path)
        stop = run['stop']
        refusal = stop.get('refusal') or {}
        window = stop.get('window') or stop.get('certified') or stop.get('timeout') or {}
        refused = next((c for c in checks if c.get('verdict') != 'certified'), None)
        map_refused = next((c for c in checks if c.get('map_verdict') != 'clear'), None)
        effective = refused if cfg['mode'] == 'only' else map_refused
        f0 = int(effective['frame_index']) if effective is not None else None
        after = gaps[f0:] if f0 is not None else gaps
        travelled = float(np.linalg.norm(np.diff(path[:f0 + 1], axis=0), axis=1).sum()) if f0 else 0.
        horizontal = float(np.linalg.norm(np.diff(path[:f0 + 1, :2], axis=0), axis=1).sum()) if f0 else 0.
        map_ok = sum(bool(c.get('map_permitted')) for c in checks)
        cert_ok = sum(c.get('verdict') == 'certified' for c in checks)
        first_contact = probe.get('first_contact_frame')
        arm = dict(
            name=directory.name, result=run.get('result'),
            unknown_policy=cfg['unknown'], lookahead_s=float(cfg['lookahead']), mode=cfg['mode'],
            decisions=len(checks), map_permitted=map_ok, certificate_certified=cert_ok,
            map_permitted_certificate_refused=sum(bool(c.get('map_permitted')) and
                                                  c.get('verdict') != 'certified' for c in checks),
            map_refused_certificate_certified=sum(not bool(c.get('map_permitted')) and
                                                  c.get('verdict') == 'certified' for c in checks),
            first_refusal_frame=f0,
            first_refusal_verdict=None if refused is None else refused.get('verdict'),
            first_refusal_gap_m=None if f0 is None else round(float(gaps[f0]), 4),
            first_refusal_position=None if refused is None else [round(v, 4) for v in refused['position']],
            first_refusal_speed_m_s=None if refused is None else refused.get('speed_m_s'),
            first_refusal_brake_m=None if refused is None else refused.get('brake_m'),
            first_refusal_occupied_cells=None if refused is None else refused.get('occupied_cells'),
            first_refusal_unlabelled_cells=None if refused is None else refused.get('unknown_cells'),
            first_refusal_query_ms=None if refused is None else refused.get('query_ms'),
            effective_refusal_frame=f0,
            effective_refusal_source=None if effective is None else ('certificate' if effective is refused else 'map'),
            first_map_refusal_frame=None if map_refused is None else map_refused['frame_index'],
            first_map_refusal_gap_m=None if map_refused is None else round(float(gaps[map_refused['frame_index']]), 4),
            distance_flown_before_refusal_m=round(travelled, 4),
            horizontal_distance_before_refusal_m=round(horizontal, 4),
            stop_window_s=window.get('window_s'),
            stop_window_inside_at_end=window.get('inside_at_end'),
            stop_entry_s=window.get('entry_s', window.get('stop_time_s')),
            speed_end_m_s=window.get('speed_end_m_s', window.get('speed_m_s')),
            anchor_error_end_m=window.get('anchor_error_end_m', window.get('anchor_error_m')),
            overshoot_m=stop.get('overshoot_m'),
            min_centre_clearance_after_refusal_m=round(float(after.min()), 4),
            min_centre_clearance_whole_run_m=round(float(gaps.min()), 4),
            contact_events=probe.get('contact_events'), contact_frames=probe.get('unique_contact_poll_frames'),
            first_contact_frame=first_contact,
            first_contact_after_refusal=None if first_contact is None or f0 is None else first_contact >= f0,
            peak_force_N=probe.get('max_net_force_L2_N'), frames=int(len(path)),
            index_ms=None if not timing else timing['index_update'],
            query_ms=None if not timing else timing['stop_query'],
            gate_ms=None if not timing else timing['gate_block'],
            budget_ms=None if not timing else timing['budget_ms'],
            worst_decision_ms=None if not timing else timing.get('worst_decision_ms'),
            index_overruns=None if not timing else timing.get('index_overruns'),
            gate_overruns=None if not timing else timing.get('gate_overruns'),
            max_delta_cells=None if not timing else timing['delta_cells'].get('max'),
        )
        summary['arms'].append(arm)
        print(json.dumps(arm, ensure_ascii=False))
    complete = [a for a in summary['arms'] if a.get('result')]
    if complete:
        summary['aggregate'] = dict(
            arms=len(complete), index_frames=sum(a['index_ms']['n'] for a in complete),
            stop_queries=sum(a['query_ms']['n'] for a in complete),
            index_max_ms=max(a['index_ms']['max'] for a in complete),
            query_max_ms=max(a['query_ms']['max'] for a in complete),
            gate_max_ms=max(a['gate_ms']['max'] for a in complete),
            index_overruns=sum(a['index_overruns'] for a in complete),
            gate_overruns=sum(a['gate_overruns'] for a in complete),
            gate_decisions=sum(a['gate_ms']['n'] for a in complete),
            full_window_contact_free=sum(a['contact_events'] == 0 and
                                         a['stop_window_s'] == 15.0 and
                                         a['stop_window_inside_at_end'] for a in complete),
        )
    (OUT / 'readback_corrected.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False),
                                                  encoding='utf-8')


if __name__ == '__main__':
    main()
