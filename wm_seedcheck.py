import numpy as np, os
J = .30
for s in range(6):
    rng = np.random.default_rng(s)
    d = np.r_[rng.uniform(-J,J,2), rng.uniform(-.4*J,.4*J)]
    print(f"seed={s}  dx={d[0]:+.3f}  dy={d[1]:+.3f}  dz={d[2]:+.3f}  |dxy|={np.linalg.norm(d[:2]):.3f}")
print("---")
print("seed 0 must be all zeros because WM_SEED=0 short-circuits before the rng call")
