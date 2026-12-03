import io, ast

def load(p):
    ls = io.open(p, encoding='utf-8', errors='replace').read().splitlines()
    hit = [l for l in ls if 'Inspection result' in l]
    return ast.literal_eval(hit[-1].split('Inspection result ', 1)[1]) if hit else None

a = load('results/campus_wm_v5_multiseed/seed1/run.log')
b = load('results/campus_wm_v5_multiseed/_onsite/run.log')
keys = ('passed', 'result', 'gate_counts', 'gate_forced', 'degraded_count',
        'false_pass_rate', 'false_pass_samples', 'observe_cost_ratio',
        'obstacle_min_center_clearance_m', 'inspection_error_m',
        'a4_same_window_regressions', 'known_free_voxels', 'occupied_voxels')
same = True
for k in keys:
    va, vb = a.get(k), b.get(k)
    eq = (va == vb)
    if not eq:
        same = False
    print(f'{k:36s} seed1={va!r:24s} onsite={vb!r}')
print('IDENTICAL' if same else 'DIVERGED')
