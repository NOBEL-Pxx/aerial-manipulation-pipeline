"""Plots and orthogonal error-energy decomposition for the four diagnostics."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE = Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
fig, axes = plt.subplots(4,2,figsize=(12,12))
report = []
for index,height in enumerate((1.60,.95,.92,.85)):
    a = np.load(BASE/f'hover_diag_{height:.2f}.npz')['data']
    t,e = a[:,0],1000*(a[:,1]-a[:,2])
    trend = np.polyval(np.polyfit(t,e,1),t)
    constant = np.full(len(e),e.mean())
    linear = trend-constant
    residual = e-trend
    energy = np.asarray([np.mean(v*v) for v in (constant,linear,residual)])
    share = energy/energy.sum()*100
    tail = e[-300:]
    row = dict(height=height,bias_mm=float(e.mean()),drift_mm=float(e[-300:].mean()-e[:300].mean()),
               detrended_std_mm=float(residual.std()),saturation_pct=float(100*a[:,-1].mean()),
               last5_bias_mm=float(tail.mean()),last5_drift_mm=float(np.ptp(tail)),
               energy_pct=share.tolist())
    report.append(row)
    axes[index,0].plot(t,e)
    axes[index,0].axhspan(-3,3,color='green',alpha=.15)
    axes[index,0].set_title(f'{height:.2f} m: error (mm), full 20 s including setpoint step')
    axes[index,1].plot(t,a[:,5:9])
    axes[index,1].set_title('Four motor thrusts (N)')
    for ax in axes[index]: ax.grid(alpha=.25); ax.set_xlabel('Time (s)')
fig.tight_layout()
fig.savefig(BASE/'diag_hover_curves.png',dpi=140)
with open(BASE/'hover_diag_summary.json','w',encoding='utf-8') as f:
    json.dump(report,f,ensure_ascii=False,indent=2)
for row in report:
    print(json.dumps(row,ensure_ascii=False))
