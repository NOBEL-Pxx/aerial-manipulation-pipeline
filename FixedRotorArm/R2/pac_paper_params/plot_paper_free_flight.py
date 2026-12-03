import os, pickle, json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

RUN="runs/free_flight_20261128_175233"
pkl=[f for f in os.listdir(os.path.join(RUN,"logs")) if f.endswith(".pkl")][0]
d=pickle.load(open(os.path.join(RUN,"logs",pkl),"rb"))
t=np.asarray(d["times"]); pos=np.asarray(d["actual_states"]["position"])
q=np.asarray(d["actual_states"]["quaternion"]); f=np.asarray(d["actual_states"]["rotor_forces"])
refx=0.695; disp=pos[:,0]-refx
from scipy.spatial.transform import Rotation
refq=np.array([np.cos(np.deg2rad(15)),0,0,np.sin(np.deg2rad(15))])
ra=Rotation.from_quat(q[:,[1,2,3,0]]); rr=Rotation.from_quat(refq[[1,2,3,0]])
att=np.degrees((ra.inv()*rr).magnitude())
fig,ax=plt.subplots(3,1,figsize=(8,7),sharex=True)
ax[0].plot(t,disp,lw=1.0,label="PAC, paper params")
ax[0].axhline(-4/11.2,ls="--",c="k",lw=1,label="ideal $-4/11.2$")
ax[0].axvspan(5,20,color="orange",alpha=0.12,label="4 N pulse")
ax[0].set_ylabel("$\\Delta x$ (m)"); ax[0].legend(loc="best",fontsize=8)
ax[0].set_title("PAC paper-parameter free flight, 4 N pulse along $-x_W$")
ax[1].plot(t,np.where((t>=5)&(t<20),-4,0),c="tab:red",lw=1.0,label="external force truth")
ax[1].plot(t,np.asarray(d["actual_states"]["contact_forces"])[:,0],c="tab:blue",lw=0.7,alpha=0.6,label="measured/impedance input")
ax[1].set_ylabel("$f_x$ (N)"); ax[1].legend(loc="best",fontsize=8)
ax[2].plot(t,att,c="tab:green",lw=1.0,label="attitude error")
ax[2].set_ylabel("attitude error (deg)"); ax[2].set_xlabel("time (s)")
ax[2].legend(loc="best",fontsize=8)
for a in ax: a.grid(alpha=0.3)
fig.tight_layout()
out=os.path.join(RUN,"PAC_FREE_FLIGHT_4N.png")
fig.savefig(out,dpi=200)
print(out)
