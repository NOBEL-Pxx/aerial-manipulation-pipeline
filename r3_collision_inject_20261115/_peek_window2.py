import json
from pathlib import Path
t = json.loads((Path(__file__).resolve().parent.parent / 'results/fixed_window_stop_20261120/table.json').read_text(encoding='utf-8'))
for r in t['cells']:
    if r['window_contact_frames']:
        print(r['cell'], 'entry', r['entry_s'], 'first contact at', r['first_contact_offset_s'],
              'frames', r['window_contact_frames'], 'end', r['end_speed_m_s'])
print('tail inside check:', min(r['end_speed_m_s'] for r in t['cells']), max(r['end_speed_m_s'] for r in t['cells']))
print('max err range:', min(r['end_error_m'] for r in t['cells']), max(r['end_error_m'] for r in t['cells']))
print('maxerr post entry:', max(r['max_anchor_error_after_entry_m'] for r in t['cells']))
print('post-entry seconds:', min(15 - r['entry_s'] for r in t['cells']), max(15 - r['entry_s'] for r in t['cells']))
