import os, json, numpy as np
V2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\health_labeled_v2"
V3 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\health_labeled_v3"
SPLITS = json.load(open(os.path.join(V3,"protocol.json"),encoding="utf-8"))["splits"]
ref = np.load(os.path.join(V2,"healthy_reference.npz"))
W,mu,sd,ys,es = ref["W"],ref["mu"],ref["sd"],ref["ys"],ref["error_sd"]
def yv(z,c): return z[c+"_post"][:,[3,4,5,9,10,11]]-z[c+"_pre"][:,[3,4,5,9,10,11]]
allv=[]
for s in SPLITS["validation"]:
    z=np.load(os.path.join(V2,"validation","seed_%d"%s,"corpus.npz"))
    fx=np.c_[(z["normal_features"]-mu)/sd,np.ones(len(z["normal_features"]))]
    err=((fx@W)*ys-yv(z,"normal"))/es
    inst=np.mean(err**2,axis=1)
    rms=np.full(len(inst),np.nan); rms[59:]=np.sqrt(np.convolve(inst,np.ones(60)/60,mode="valid"))
    base=np.nanmedian(rms[60:240]); sc=rms/base; sc[:240]=np.nan
    allv.append(sc[np.isfinite(sc)])
allv=np.concatenate(allv)
p99=np.percentile(allv,99); thr=p99*1.10
print("p99 = %.17g" % p99)
print("thr = %.17g" % thr)
