import os, json, numpy as np
V2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\health_labeled_v2"
SPLITS = json.load(open(os.path.join(V2,"protocol.json"),encoding="utf-8"))["splits"]
ref = np.load(os.path.join(V2,"healthy_reference.npz"))
W,mu,sd,ys,error_sd = ref["W"],ref["mu"],ref["sd"],ref["ys"],ref["error_sd"]
B0,B1,ELIG = 60,240,240
def yv(z,c): return z[c+"_post"][:,[3,4,5,9,10,11]] - z[c+"_pre"][:,[3,4,5,9,10,11]]
def load(split,seed):
    p=os.path.join(V2,split,"seed_%d"%seed)
    return np.load(os.path.join(p,"corpus.npz")),json.load(open(os.path.join(p,"schema.json"),encoding="utf-8"))
def rms_seq(z,c):
    fx=np.c_[(z[c+"_features"]-mu)/sd,np.ones(len(z[c+"_features"]))]
    err=((fx@W)*ys-yv(z,c))/error_sd
    inst=np.mean(err**2,axis=1); n=len(inst)
    r=np.full(n,np.nan)
    if n>=60: r[59:]=np.sqrt(np.convolve(inst,np.ones(60)/60,mode="valid"))
    return r
def selfcal(r):
    base=np.nanmedian(r[B0:B1]); out=np.full_like(r,np.nan)
    if np.isfinite(base) and base>0: out=r/base
    out[:ELIG]=np.nan
    return out
# 1) 汇集验证 normal 全部合格帧 → p99
allv=[]
for s in SPLITS["validation"]:
    z,_=load("validation",s); sc=selfcal(rms_seq(z,"normal"))
    allv.append(sc[np.isfinite(sc)])
allv=np.concatenate(allv)
p99=float(np.percentile(allv,99))
thr=float(p99*1.10)
print("验证 normal 合并 p99=%.4f → 预注册阈值=p99×1.10=%.4f"%(p99,thr))
# 2) 验证 fault 故障前段（4s 到 onset）是否误报
for s in SPLITS["validation"]:
    z,sch=load("validation",s)
    onset=float(np.ceil(sch["onset_s"]*60-1e-10)/60)
    of=int(onset*60)
    for c in ["gain080","gain060"]:
        sc=selfcal(rms_seq(z,c))
        pre=sc[np.isfinite(sc) & (np.arange(len(sc))<of)]
        print("val %d %s 故障前(4s-onset) max=%.3f %s"%(s,c,np.nanmax(pre) if pre.size else np.nan,"<阈OK" if pre.size and np.nanmax(pre)<thr else ">阈!"))
