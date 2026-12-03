import json
from pathlib import Path

p = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\supercover_audit_20261120\report.json')
rep = json.loads(p.read_text(encoding='utf-8'))
for r in rep:
    print(r['run'])
    for k in ('checks', 'replayed_matches_recorded', 'flips', 'fine_flips',
              'queries_with_extra_cells', 'extra_unknown_total', 'fine_cells_missing_total',
              'tube_cells_total', 'tube_missing_sampled_total', 'tube_missing_occupied_total',
              'verdict_counts_replayed', 'verdict_counts_supercover'):
        print('   ', k, r.get(k))
