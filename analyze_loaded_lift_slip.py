"""Figures and compact metrics from recorded physical experiments only."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parent/'results'

def load(folder):
    return np.load(folder/'data.npz')['data'],json.loads((folder/'summary.json').read_text())

def main():
    lift=ROOT/'loaded_lift_v3'
    fig,axes=plt.subplots(2,2,figsize=(11,7),layout='constrained')
    metrics=[]
    for column,mass in enumerate((20,100)):
        for mode in ('v2','v3'):
            a,s=load(lift/f'{mode}_mass{mass:03d}_seed1106')
            b=a[np.isin(a[:,1],[3,4])];t=b[:,0]-b[0,0]
            axes[0,column].plot(t,(b[:,13]-b[:,24])*1000,label=mode)
            axes[1,column].plot(t,(b[:,4]-a[a[:,1]==0][-1,4])*1000,label=mode)
            metrics.append(dict(controller=mode,mass_g=mass,z_max_mm=s['lift_hold_height_error_max_mm'],combined_pass=s['combined_pass']))
        axes[0,column].axhspan(-5,5,color='green',alpha=.08)
        axes[0,column].set(title=f'{mass} g: UAV height tracking',ylabel='z - reference [mm]')
        axes[1,column].set(title='Payload lift from support',ylabel='Lift [mm]',xlabel='Time from lift start [s]')
        for ax in axes[:,column]:ax.legend();ax.grid(alpha=.25)
    fig.savefig(lift/'height_ab.png',dpi=170);plt.close(fig)
    (lift/'compact_metrics.json').write_text(json.dumps(metrics,indent=2),encoding='utf-8')
    slip=ROOT/'slip_compensation_final'
    if not (slip/'adaptive_mu050_seed1106/summary.json').exists():return
    fig,axes=plt.subplots(3,2,figsize=(12,9),layout='constrained')
    metrics=[]
    for column,mu in enumerate((100,50)):
        for mode in ('fixed','adaptive'):
            case_root=slip if mode=='adaptive' else ROOT/'slip_compensation_v1'
            a,s=load(case_root/f'{mode}_mu{mu:03d}_seed1106')
            b=a[np.isin(a[:,1],[3,4])];t=b[:,0]-b[0,0]
            axes[0,column].plot(t,b[:,39]*1000,label=mode)
            axes[1,column].plot(t,b[:,15:17].mean(1),label=mode+' measured')
            axes[1,column].plot(t,b[:,37],ls='--',alpha=.65,label=mode+' target')
            axes[2,column].plot(t,(b[:,4]-a[a[:,1]==0][-1,4])*1000,label=mode)
            metrics.append(dict(case=mode,mu=mu/1000,**s))
        axes[0,column].set(title=f'mu = {mu/1000}: tool-relative downward motion',ylabel='Downward displacement [mm]')
        axes[1,column].set(ylabel='Mean jaw force [N]');axes[1,column].axhline(4,color='r',ls=':',label='Overload threshold')
        axes[2,column].set(ylabel='Payload lift [mm]',xlabel='Time from lift start [s]')
        for ax in axes[:,column]:ax.legend(fontsize=8);ax.grid(alpha=.25)
    fig.savefig(slip/'slip_ab.png',dpi=170);plt.close(fig)
    (slip/'compact_metrics.json').write_text(json.dumps(metrics,indent=2),encoding='utf-8')

if __name__=='__main__':main()
