import json
from pathlib import Path

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\supercover_audit_20261120')
rows = json.loads((R / 'guarded_fallback_gui_v2_20261119_visible_guarded.json').read_text(encoding='utf-8'))
bad = [r for r in rows if r['recorded'] != r['replayed']]
print('mismatches', len(bad))
for r in bad:
    print(r['seq'], r['sample'], 'recorded', r['recorded'], 'replayed', r['replayed'],
          'cor_s', r['cor_s'], 'horizon', round(r['horizon'], 3))
q = [r for r in rows if r['seq'] == bad[0]['seq']][0]
print(q)
