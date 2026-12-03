import json, pathlib, numpy as np
ROOT = pathlib.Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
def stat(p, tag):
    rows = [json.loads(x) for x in p.read_text(encoding='utf-8').splitlines()]
    rows = [r for r in rows if 'requested_ref' in r and r.get('phase') == 'Inspect route']
    rv = np.asarray([r.get('ref_velocity', [0, 0, 0]) for r in rows], float)
    sp = np.linalg.norm(rv, axis=1)
    print(tag, 'cruise frames', len(rows), 'ref_speed mean %.4f max %.4f zero_frac %.3f' % (
        sp.mean(), sp.max(), float((sp < 1e-9).mean())))
for p in sorted(ROOT.glob('results/**/global_frames.jsonl'))[:6]:
    stat(p, str(p.parent.relative_to(ROOT / 'results')))
