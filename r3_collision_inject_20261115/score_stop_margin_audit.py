"""Score all physics ticks, including settling after task trajectory ends."""
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT/'results/stop_margin_audit_20261119'
def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    figure, axes = plt.subplots(2,1,figsize=(10,7),sharex=True)
    scores = []
    for name,*_ in json.loads((OUT/'PREREG.json').read_text())['cases']:
        directory = OUT/name
        if name=='delay02' and not (directory/'global_frames.jsonl').exists():
            directory=OUT/'delay02_retry'
        if not (directory/'global_frames.jsonl').exists():
            continue
        rows = [json.loads(line) for line in (directory/'global_frames.jsonl').read_text().splitlines()]
        probe = json.loads((directory/'contact_probe.json').read_text())
        p = np.array([r['position'] for r in rows])
        lo = np.array([7.529372469169174,-26.968663964602037,8.])-np.array([2.5,2.5,4])
        hi = lo+np.array([5,5,8])
        distance = np.linalg.norm(np.maximum(np.maximum(lo-p,p-hi),0),axis=1)
        settle = next(i for i,r in enumerate(rows) if r['phase']=='post_halt_settle')
        refusal = next((i for i,r in enumerate(rows) if r['guard_wait']>0),None)
        count = np.diff([0]+[r['contact_frames'] for r in rows])
        score = dict(case=name,first_frame=rows[0]['frame'],last_frame=rows[-1]['frame'],
            ticks=len(rows),halt_frame=rows[settle-1]['frame'],
            first_refusal_frame=rows[refusal]['frame'] if refusal is not None else None,
            first_contact_frame=probe['first_contact_frame'],
            task_contacts=int(count[:settle].sum()),settling_contacts=int(count[settle:].sum()),
            full_contacts=probe['unique_contact_poll_frames'],
            task_min_center_m=float(distance[:settle].min()),full_min_center_m=float(distance.min()),
            task_directional_gap_proxy_m=float(distance[:settle].min()-.2505),
            full_directional_gap_proxy_m=float(distance.min()-.2505),
            speed_at_refusal_m_s=float(np.linalg.norm(rows[refusal]['velocity'])) if refusal is not None else None,
            speed_at_halt_m_s=float(np.linalg.norm(rows[settle-1]['velocity'])),
            frame_contiguous=all(b['frame']==a['frame']+1 for a,b in zip(rows,rows[1:])))
        assert len(rows)==probe['polled_frames'] and score['frame_contiguous']
        assert score['task_contacts']+score['settling_contacts']==score['full_contacts']
        scores.append(score)
        times = (np.array([r['frame'] for r in rows])-rows[settle-1]['frame'])/60
        mask = times>=-4
        axes[0].plot(times[mask],distance[mask],label=name)
        axes[1].plot(times[mask],np.array([r['contact_frames'] for r in rows])[mask],label=name)
    (OUT/'score.json').write_text(json.dumps(scores,indent=2),encoding='utf-8')
    axes[0].axhline(.2505,color='red',ls='--',label='Directional reach proxy (not full body)')
    axes[0].set_ylabel('Center-to-box distance (m)')
    axes[1].set_ylabel('Cumulative contact poll frames')
    axes[1].set_xlabel('Seconds relative to task halt')
    for axis in axes:
        axis.axvline(0,color='black',ls=':')
        axis.grid(alpha=.25)
        axis.legend(fontsize=8)
    figure.tight_layout()
    figure.savefig(OUT/'stop_margin.png',dpi=180)
    plt.close(figure)
    print(json.dumps(scores,indent=2))
if __name__=='__main__':
    main()
