import io, ast, sys, glob, os

def summarize(path):
    ls = io.open(path, encoding='utf-8', errors='replace').read().splitlines()
    hit = [l for l in ls if 'Inspection result' in l]
    if not hit:
        return None
    return ast.literal_eval(hit[-1].split('Inspection result ', 1)[1])

rows = []
for p in sorted(glob.glob('results/campus_wm_v5_multiseed/seed*/run.log')):
    tag = os.path.basename(os.path.dirname(p))
    d = summarize(p)
    if d is None:
        rows.append((tag, 'NO_RESULT'))
        continue
    rows.append((tag, d))

def g(d, k, nd=None):
    v = d.get(k)
    if v is None:
        return 'None'
    if isinstance(v, float) and nd is not None:
        return round(v, nd)
    return v

for tag, d in rows:
    if d == 'NO_RESULT':
        print(tag, 'NO_RESULT')
        continue
    print(
        tag,
        'passed=', g(d, 'passed'),
        'result=', g(d, 'result'),
        'gates=', g(d, 'gate_counts'),
        'forced=', g(d, 'gate_forced'),
        'degraded=', g(d, 'degraded_count'),
        'fpr=', g(d, 'false_pass_rate'), '/', g(d, 'false_pass_samples'),
        'cost=', g(d, 'observe_cost_ratio', 4),
        'clr=', g(d, 'obstacle_min_center_clearance_m', 3),
        'err=', g(d, 'inspection_error_m', 4),
        'a4=', g(d, 'a4_same_window_regressions'),
        'seed=', g(d, 'seed'),
        'goal=', [round(v, 2) for v in d.get('goal', [])],
    )
