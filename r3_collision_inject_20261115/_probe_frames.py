import json, pathlib, numpy as np
ROOT = pathlib.Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
run = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'
ev = (run / 'evidence.jsonl').read_text(encoding='utf-8').splitlines()
q = [json.loads(x) for x in ev if '"guarded_query"' in x]
print('queries', len(q))
print('keys', sorted(q[0].keys()))
print({k: q[0][k] for k in list(q[0])[:8] if not isinstance(q[0][k], (list, dict))})
fr = [json.loads(x) for x in (run / 'global_frames.jsonl').read_text(encoding='utf-8').splitlines()]
print('frames', len(fr), 'keys', sorted(fr[0].keys()))
