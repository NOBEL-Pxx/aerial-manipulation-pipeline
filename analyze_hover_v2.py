"""Compare unchanged baseline with the vertical-feedback-only replacement."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
BASE=Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
OUT=Path(__file__).parent/'results'/'hover_v2'
OUT.mkdir(exist_ok=True)
fig,axes=plt.subplots(2,2,figsize=(11,7))
summary=[]
for ax,h in zip(axes.flat,(1.6,.95,.92,.85)):
    for label,prefix in [('baseline','hover'),('v2','hover_v2')]:
        a=np.load(BASE/f'{prefix}_diag_{h:.2f}.npz')['data']
        e=a[:,1]-a[:,2]; step=h-a[0,1]
        overshoot=max(0.,float(np.max(e*np.sign(step))))
        entry=next((float(a[i,0]) for i in range(len(e)) if np.max(np.abs(e[i:]))<=.003),None)
        row=dict(controller=label,height=h,steady_mm=float(e[-300:].mean()*1000),
                 steady_peak_mm=float(abs(e[-300:]).max()*1000),
                 last5_peak_to_peak_mm=float(np.ptp(e[-300:])*1000),
                 entry_s=entry,overshoot_mm=overshoot*1000,
                 overshoot_percent=overshoot/abs(step)*100,
                 saturation_percent=float(a[:,-1].mean()*100))
        summary.append(row)
        ax.plot(a[:,0],e*1000,label=label)
    ax.axhspan(-3,3,color='green',alpha=.15)
    ax.set(title=f'Target {h:.2f} m',xlabel='Time (s)',ylabel='Height error (mm)')
    ax.legend(); ax.grid(alpha=.3)
fig.tight_layout();fig.savefig(OUT/'comparison.png',dpi=160)
(OUT/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
print(json.dumps(summary,indent=2))
