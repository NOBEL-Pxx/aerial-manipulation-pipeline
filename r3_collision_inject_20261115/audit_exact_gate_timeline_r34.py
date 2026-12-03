"""Extract the takeoff/authorization timeline for the r34 exact-gate run.

No arm or compile timestamps exist, so this records what the log can prove:
the first logged frame, the first gate decision (a refusal), the vertical
distance covered before that decision, and the absence of any CLEAR.  It
deliberately does not invent t_compiled or t_armed.
"""
from pathlib import Path
import json

ROOT = Path(__file__).resolve().parent.parent
CASE = ROOT / 'results' / 'exact_gate_r33' / 'visible_exact_la04_w15b'
OUT = ROOT / 'results' / 'exact_gate_audit_r34' / 'timeline.json'

frames = [json.loads(line) for line in (CASE / 'global_frames.jsonl').read_text().splitlines()]
summary = json.loads((CASE / 'summary.json').read_text())
refusal = next(e for e in summary['events'] if e['kind'] == 'stop_entered')
index = next(i for i, f in enumerate(frames) if abs(f['time_s'] - 8.933333333333334) < 1e-9)

first = frames[0]
at_refusal = frames[index]
out = {
    'schema': 'exact_gate_timeline_v1',
    'case': 'visible_exact_la04_w15b',
    'scope': 'MissionLegs',
    'takeoff_certified': False,
    'first_logged_frame': {
        'index': 0, 'global_frame': first['frame'], 'time_s': first['time_s'],
        'position': first['position'], 'velocity': first['velocity'],
    },
    'first_gate_decision': {
        'index': index, 'global_frame': at_refusal['frame'], 'time_s': at_refusal['time_s'],
        'verdict': 'refuse',
        'segment': refusal['segment'],
        'position': refusal['position'], 'velocity': refusal['velocity'],
        'speed_m_s': sum(v * v for v in refusal['velocity']) ** 0.5,
        'clear_count_before': summary['gate_counts']['clear'],
    },
    'climb_before_first_decision_m': refusal['position'][2] - first['position'][2],
    'gate_counts': summary['gate_counts'],
    'cold_start_ms': 1415.486,
    'compile_arm_motion_order_measured': False,
    'note': 'The first gate decision is the refusal; the vehicle has already climbed 6.643 m. '
            'Takeoff is outside the certification scope and no independent guard is claimed. '
            'The cold-start figure is not placed on this timeline because the run did not '
            'timestamp compilation or arming.',
}
OUT.parent.mkdir(parents=True, exist_ok=True)
OUT.write_text(json.dumps(out, indent=2), encoding='utf-8')
print(json.dumps(out, indent=2))
