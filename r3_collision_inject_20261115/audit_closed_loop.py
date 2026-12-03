"""Read the closed-loop runs back: was the permit withdrawn by a refused certificate,
and did the stop the loop then executed actually certify?

Per arm the script reports:
  decision ticks, how many were permitted by the map rule, by the certificate,
  how many carried unlabelled cells in the braking sweep, the frame and pose of the
  first refusal, the gap to the box there and at the closest approach, the stop the
  loop executed and whether it certified, and the 60 Hz timings from timing.json.
"""
import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/closed_loop_20261121'
BARRIER = np.array([7.529372469169174, -26.968663964602037, 8.0])
SCALE = np.array([5., 5., 8.])


def box_distance(points):
    gap = np.maximum(np.abs(np.asarray(points, float) - BARRIER) - SCALE / 2., 0.)
    return np.linalg.norm(gap, axis=1)


def load(path):
    return json.loads(path.read_text(encoding='utf-8')) if path.exists() else None


def read_evidence(path):
    checks = []
    if not path.exists():
        return checks
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            row = json.loads(line)
            if row.get('kind') == 'prospective_check':
                checks.append(row)
    return checks


def main():
    summary = dict(schema='closed_loop_readback_v2', arms=[])
    for directory in sorted(p for p in OUT.iterdir() if p.is_dir()):
        run = load(directory / 'summary.json')
        timing = (load(directory / 'timing.json') or {}).get('stats')
        probe = load(directory / 'contact_probe.json') or {}
        checks = read_evidence(directory / 'evidence.jsonl')
        if run is None:
            summary['arms'].append(dict(name=directory.name, status='incomplete',
                                        prospective_records=len(checks)))
            continue
        stop = run.get('stop', {})
        refusal = stop.get('refusal') or {}
        path = np.load(directory / 'flight.npy') if (directory / 'flight.npy').exists() else None
        gaps = box_distance(path) if path is not None and len(path) else None
        clearance = float(gaps.min()) if gaps is not None else None
        closest = int(np.argmin(gaps)) if gaps is not None else None
        map_ok = sum(1 for c in checks if c.get('map_permitted'))
        cert_ok = sum(1 for c in checks if c.get('verdict') == 'certified')
        gap = sum(1 for c in checks if c.get('map_permitted') and c.get('verdict') != 'certified')
        over = sum(1 for c in checks if not c.get('map_permitted') and c.get('verdict') == 'certified')
        unknown_decisions = [c for c in checks if c.get('unknown_cells')]
        first_refused = next((c for c in checks if c.get('verdict') != 'certified'), None)
        f0 = None if first_refused is None else int(first_refused['frame_index'])
        arm = dict(
            name=directory.name,
            result=run.get('result'),
            decisions=len(checks),
            map_permitted=map_ok,
            certificate_certified=cert_ok,
            map_permitted_certificate_refused=gap,
            map_refused_certificate_certified=over,
            decisions_with_unlabelled_cells=len(unknown_decisions),
            max_unlabelled_cells=max([c['unknown_cells'] for c in unknown_decisions], default=0),
            first_refusal_frame=f0,
            first_refusal_verdict=None if first_refused is None else first_refused.get('verdict'),
            first_refusal_gap_m=None if gaps is None or f0 is None else round(float(gaps[f0]), 4),
            first_refusal_position=None if first_refused is None else [round(v, 4) for v in first_refused['position']],
            first_refusal_speed_m_s=None if first_refused is None else first_refused.get('speed_m_s'),
            first_refusal_brake_m=None if first_refused is None else first_refused.get('brake_m'),
            first_refusal_first_offence_m=None if first_refused is None else first_refused.get('first_offence_m'),
            first_refusal_occupied_cells=None if first_refused is None else first_refused.get('occupied_cells'),
            first_refusal_unlabelled_cells=None if first_refused is None else first_refused.get('unknown_cells'),
            first_refusal_query_ms=None if first_refused is None else first_refused.get('query_ms'),
            refusal_speed_m_s=refusal.get('speed_m_s'),
            stop_certified=bool(stop.get('certified')),
            stop_time_s=(stop.get('certified') or {}).get('stop_time_s'),
            anchor_error_m=(stop.get('certified') or {}).get('anchor_error_m'),
            overshoot_m=stop.get('overshoot_m'),
            min_centre_clearance_m=None if clearance is None else round(clearance, 4),
            closest_frame=closest,
            end_gap_m=None if gaps is None else round(float(gaps[-1]), 4),
            contact_events=probe.get('contact_events'),
            contact_frames=probe.get('unique_contact_poll_frames'),
            peak_force_N=probe.get('max_net_force_L2_N'),
            frames=None if path is None else int(len(path)),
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

    (OUT / 'readback.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding='utf-8')


if __name__ == '__main__':
    main()
