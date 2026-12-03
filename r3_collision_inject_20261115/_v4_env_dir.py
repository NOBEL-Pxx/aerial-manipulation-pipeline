import sys
sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
import numpy as np
from guarded_inspection_v3 import _lattice_cells
from guarded_inspection_v4 import _cells

CELL, R = .75, .55
OFF = np.array([(x, y, z) for x in (-R, 0., R) for y in (-R, 0., R) for z in (-R, 0., R)])
rng = np.random.default_rng(11)
only3 = only4 = both = 0
for n in range(300):
    p = rng.uniform([0, 0, 0], [3, 3, 3])
    q = p + rng.normal(0, .7, 3)
    c = _lattice_cells(p, q, CELL)
    e3 = {tuple(np.round((np.asarray(x) + o) / CELL) * CELL) for x in c for o in OFF}
    e4 = _cells(p, q, R, CELL)
    only3 += len(e3 - e4); only4 += len(e4 - e3); both += len(e3 & e4)
print('mean |v3 only|', only3 / 300, 'mean |v4 only|', only4 / 300, 'mean |both|', both / 300)
