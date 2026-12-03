import json
from pathlib import Path
t = json.loads((Path(__file__).resolve().parent.parent / 'results/fixed_window_stop_20261120/table.json').read_text(encoding='utf-8'))
for r in t['cells'] + t['arms']:
    name = r.get('cell') or r.get('arm')
    print(f"{name:>12} entry {r['entry_s']:>7} endv {r['end_speed_m_s']:.6f} endp {r['end_error_m']:.6f} "
          f"out {r['frames_outside_after_entry']} last {r['last_outside_s']} "
          f"maxerr {r['max_anchor_error_after_entry_m']} ct {r['window_contact_frames']}")
