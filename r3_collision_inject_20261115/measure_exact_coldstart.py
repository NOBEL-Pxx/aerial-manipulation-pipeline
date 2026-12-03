"""Time a genuinely cold start of the exact predicate.

The in-loop warm-up reported in the paper removes compilation from the
first safety-critical query.  This script measures what that warm-up avoids:
a fresh numba cache, import of the module, and the first call of capsule_hits.
The cache directory is unique to this run so a previous compile cannot be
mistaken for cold start.
"""
from pathlib import Path
import json
import os
import tempfile
import time

import numpy as np

PAPER = Path(__file__).resolve().parent
OUT = PAPER.parent / 'results' / 'exact_coldstart_r33'
cache = Path(tempfile.gettempdir()) / 'numba_cold_r33_measure'
if cache.exists():
    for p in sorted(cache.rglob('*'), reverse=True):
        p.unlink() if p.is_file() else p.rmdir()
os.environ['NUMBA_CACHE_DIR'] = str(cache)

t0 = time.perf_counter()
import exact_geometry as eg  # noqa: E402
t1 = time.perf_counter()
pts = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
result = eg.capsule_hits(pts, 0.433, set(), set())
t2 = time.perf_counter()

out = dict(
    schema='exact_coldstart_v1',
    cache_dir=str(cache),
    import_ms=round((t1 - t0) * 1000, 3),
    first_call_ms=round((t2 - t1) * 1000, 3),
    total_ms=round((t2 - t0) * 1000, 3),
    result=result,
    note='fresh numba cache; Python import plus first compiled call',
)
OUT.mkdir(parents=True, exist_ok=True)
(OUT / 'summary.json').write_text(json.dumps(out, indent=2), encoding='utf-8')
print(json.dumps(out, indent=2))
