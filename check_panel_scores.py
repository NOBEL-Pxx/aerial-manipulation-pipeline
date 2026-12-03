import numpy as np
p = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\health_labeled_v3\gui_harness_3806\v3_fresh_scores.npz"
z = np.load(p)
print("keys:", z.files)
for c in ["normal","gain060"]:
    sc = z[c+"_selfcal"]
    fin = sc[np.isfinite(sc)]
    if fin.size:
        pre = sc[300:420][np.isfinite(sc[300:420])]
        post = sc[600:][np.isfinite(sc[600:])]
        print("%s selfcal: 全段 p50=%.3f max=%.3f | 故障前(5-7s) p50=%.3f max=%.3f | 故障后(10s+) p50=%.3f max=%.3f" % (
            c, np.nanpercentile(fin,50), np.nanmax(fin),
            np.percentile(pre,50), np.max(pre), np.percentile(post,50), np.max(post)))
    rms = z[c+"_orig_inn"]; fr = rms[np.isfinite(rms)]
    print("%s orig_inn: p50=%.3f max=%.3f (V2 阈值 1.5045)" % (c, np.nanpercentile(fr,50), np.nanmax(fr)))
    rho = z[c+"_rho"]; frho = rho[np.isfinite(rho)]
    print("%s rho: p50=%.3f max=%.3f (V2 阈值 1.0325)" % (c, np.nanpercentile(frho,50), np.nanmax(frho)))
