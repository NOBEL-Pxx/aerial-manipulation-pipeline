import json
from pathlib import Path

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\fixed_window_stop_20261120')
t = json.loads((R / 'table.json').read_text(encoding='utf-8'))
rows = list(t['cells']) + list(t.get('arms', []))

maxv = maxe = 0.0
for r in rows:
    name = r['cell']
    sj = json.loads((R / name / 'summary.json').read_text(encoding='utf-8'))
    w = (sj.get('stop') or {}).get('window') or {}
    vl, el = w.get('speed_end_m_s'), w.get('anchor_error_end_m')
    vt, et = r.get('end_speed_m_s'), r.get('end_error_m')
    if None in (vl, el, vt, et):
        print('MISSING', name, vl, el, vt, et); continue
    dv, de = abs(vl - vt), abs(el - et)
    maxv, maxe = max(maxv, dv), max(maxe, de)
    print(f"{name:18s} loop {vl:.5f} {el*1e3:7.3f}mm | tab {vt:.5f} {et*1e3:7.3f}mm  "
          f"dv={dv:.2e} de={de:.2e} cert={r.get('certified')} "
          f"out={r.get('frames_outside_after_entry')} contact={r.get('window_contact_frames')} "
          f"frames={r.get('frames')}")
print('max dv', maxv, 'max de', maxe)
