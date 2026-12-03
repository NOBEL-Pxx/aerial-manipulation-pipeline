import sys, time
sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
import numpy as np
from guarded_inspection_v3 import _lattice_cells
from guarded_inspection_v4 import _cells, guarded_motion_evidence as g4
from guarded_inspection_v3 import guarded_motion_evidence as g3

CELL = .75
R = .55
rng = np.random.default_rng(7)

corr_mis = 0
max_extra = 0
examples = []
for n in range(2000):
    p = rng.uniform([0, 0, 0], [3, 3, 3])
    q = p + rng.normal(0, .6, 3)
    a = _lattice_cells(p, q, CELL)
    b = _cells(p, q, 0., CELL)
    if a != b:
        corr_mis += 1
        if len(examples) < 3:
            examples.append((p, q, sorted(a - b)[:3], sorted(b - a)[:3]))
print('corridor mismatches', corr_mis, '/2000')
for e in examples:
    print(' p', np.round(e[0], 3), 'q', np.round(e[1], 3), 'v3only', e[2], 'v4only', e[3])

# envelope comparison
env_mis = 0
for n in range(200):
    p = rng.uniform([0, 0, 0], [3, 3, 3])
    q = p + rng.normal(0, .6, 3)
    off = np.array([(x, y, z) for x in (-R, 0., R) for y in (-R, 0., R) for z in (-R, 0., R)])
    c34 = _lattice_cells(p, q, CELL)
    env3 = {tuple(np.round((np.asarray(c) + o) / CELL) * CELL) for c in c34 for o in off}
    env4 = _cells(p, q, R, CELL)
    if env3 != env4:
        env_mis += 1
print('envelope mismatches', env_mis, '/200')

# verdict-level agreement on random synthetic maps
occ = {tuple(np.round(rng.uniform([0, 0, 0], [3, 3, 3]) / CELL) * CELL) for _ in range(15)}
free = {tuple(np.round(rng.uniform([0, 0, 0], [3, 3, 3]) / CELL) * CELL) for _ in range(200)}
free -= occ
diff = 0
for n in range(500):
    p = rng.uniform([0, 0, 0], [3, 3, 3])
    q = p + rng.normal(0, .8, 3)
    v = rng.normal(0, .3, 3)
    r3 = g3(p, q, v, occ, free)
    r4 = g4(p, q, v, occ, free)
    if r3['verdict'] != r4['verdict']:
        diff += 1
print('verdict differences on synthetic maps', diff, '/500')

t0 = time.perf_counter()
for n in range(500):
    g4(np.array([0., 0., 0.]), np.array([.4, .9, .1]), np.array([.2, 0, 0]), occ, free)
print('v4 mean ms', (time.perf_counter() - t0) / 500 * 1e3)
t0 = time.perf_counter()
for n in range(500):
    g3(np.array([0., 0., 0.]), np.array([.4, .9, .1]), np.array([.2, 0, 0]), occ, free)
print('v3 mean ms', (time.perf_counter() - t0) / 500 * 1e3)
