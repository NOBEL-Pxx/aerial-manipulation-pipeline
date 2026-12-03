import json
from pathlib import Path

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\second_gate_v4_20261120')
V3 = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\v3_visible_causal_20261120')
for name, run in [('v4_cell', R / 'visible_v4_cell'), ('v4_doc', R / 'visible_v4_doc'),
                  ('v3_arm', V3 / 'visible_v3_brake'), ('v2_arm', V3 / 'visible_v2_brake')]:
    ev = [json.loads(x) for x in (run / 'evidence.jsonl').read_text(encoding='utf-8').splitlines()]
    q = [r for r in ev if r['kind'] == 'guarded_query']
    counts = {}
    for r in q:
        counts[r['verdict']] = counts.get(r['verdict'], 0) + 1
    first = next((r for r in q if r['verdict'] != 'clear'), None)
    ref = next((r for r in ev if r['kind'] in ('fixed_stop_anchor', 'audit_refusal_trigger')), None)
    print(f"{name:9s} queries={len(q):4d} {counts} first_nonclear_seq={None if not first else first['sequence']}"
          f" pos={None if not first else [round(x,4) for x in first['position']]}")
    if first:
        print('          rule', first.get('rule'), 'env_cells', first.get('total'), 'occ', first.get('occupied'),
              'corr', first.get('corridor_total'), 'corr_unknown', first.get('corridor_unknown'))
    print('          anchor/first event:', None if not ref else (ref['kind'], ref.get('position')))
    stop = json.loads((run / 'summary.json').read_text(encoding='utf-8'))
    print('          stop reason', (stop.get('stop') or {}).get('reason'),
          'refusal pos', [round(x, 4) for x in (stop.get('stop') or {}).get('refusal', {}).get('position', [])])
