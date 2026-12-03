import numpy as np, os
v2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\health_labeled_v2"
for split, seed in [("train","3306"),("validation","3406"),("test","3507"),("test","3508"),("test","3509")]:
    p = os.path.join(v2, split, "seed_"+seed, "normal_scores.npz")
    z = np.load(p)
    print("=== %s/%s normal ===" % (split, seed))
    for k in z.files:
        v = z[k]
        if np.issubdtype(v.dtype, np.number) and v.ndim == 1:
            vv = v[np.isfinite(v)]
            print("  %-20s n=%d nan=%d  finite: min=%.4g p50=%.4g p99=%.4g max=%.4g" % (
                k, v.size, int(np.isnan(v).sum()), vv.min(), np.percentile(vv,50), np.percentile(vv,99), vv.max()))
        elif np.issubdtype(v.dtype, np.number):
            print("  %-20s %s" % (k, v.shape))
