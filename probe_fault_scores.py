import numpy as np, os
v2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\health_labeled_v2"
print("=== 故障 episode 分数（测试集，故障后段） ===")
for seed in ["3506","3507","3508","3509","3510","3511"]:
    for case in ["gain080","gain060"]:
        p = os.path.join(v2, "test", "seed_"+seed, case+"_scores.npz")
        z = np.load(p)
        # 故障注入在 7-9s（~420-540 帧），取故障后 10s 的分数
        for k in ["rho","innovation"]:
            v = z[k][np.isfinite(z[k])]
            post = v[600:] if v.size > 600 else v
            pre = v[:420] if v.size > 420 else v
            print("  %s/%s %-10s pre(0-7s): p50=%.3g p99=%.3g max=%.3g | post(10s+): p50=%.3g p99=%.3g max=%.3g" % (
                seed, case, k,
                np.percentile(pre,50), np.percentile(pre,99), pre.max(),
                np.percentile(post,50), np.percentile(post,99), post.max()))
