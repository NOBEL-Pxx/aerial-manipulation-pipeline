import json,hashlib
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/independent_braking_20261121'
def main():
    protocol=json.loads((OUT/'PREREG.json').read_text());scores=[]
    assert all(hashlib.sha256((Path(protocol['source'])/n).read_bytes()).hexdigest()==h for n,h in protocol['source_hashes'].items())
    for case in protocol['cases']:
        d=OUT/case['name']
        if not (d/'global_frames.jsonl').exists():continue
        rows=[json.loads(x) for x in (d/'global_frames.jsonl').read_text().splitlines()]
        ev=[json.loads(x) for x in (d/'evidence.jsonl').read_text().splitlines()]
        summary=json.loads((d/'summary.json').read_text());probe=json.loads((d/'contact_probe.json').read_text())
        barrier=next(x for x in summary['events'] if x['kind']=='ablate_box')
        lo=np.array(barrier['barrier'])-np.array(barrier['scale'])/2
        hi=lo+np.array(barrier['scale'])
        trigger=next(x for x in ev if x['kind']=='audit_refusal_trigger')
        i=next(i for i,r in enumerate(rows) if r['guard_wait']>0)
        h=next(i for i,r in enumerate(rows) if r['phase']=='post_halt_settle')
        anchor=np.array(rows[i]['requested_ref']);p=np.array([r['position'] for r in rows])
        increments=np.diff([0]+[r['contact_frames'] for r in rows])
        assert len(rows)==probe['polled_frames'] and len(rows)-h==300
        assert all(b['frame']==a['frame']+1 for a,b in zip(rows,rows[1:]))
        drift=float(np.linalg.norm(np.array([r['requested_ref'] for r in rows[i:]])-anchor,axis=1).max());assert drift==0
        error=float(np.linalg.norm(p[-1]-anchor));speed=float(np.linalg.norm(rows[-1]['velocity']))
        label=probe['unique_contact_poll_frames']==0 and error<=.05 and speed<=.02
        expected=protocol['expected_endpoint_labels'][f"{case['speed']:.2f}_{case['distance']:.2f}"]
        v=np.array(trigger['velocity'])
        result=dict(**case,goal=summary['goal'],barrier=barrier['barrier'],
            refusal_position=trigger['position'],refusal_velocity=trigger['velocity'],
            measured_speed=float(np.linalg.norm(v)),heading_deg=float(np.degrees(np.arctan2(v[1],v[0]))),
            actual_refusal_distance=trigger['actual_center_m'],
            min_center_m=float(np.linalg.norm(np.maximum(np.maximum(lo-p,p-hi),0),axis=1).min()),
            task_contacts=int(increments[:h].sum()),post_halt_contacts=int(increments[h:].sum()),
            full_contacts=probe['unique_contact_poll_frames'],final_error_m=error,final_speed_m_s=speed,
            passed=label,expected_previous_label=expected,label_reproduced=label==expected,
            sensor_errors=probe['errors'])
        assert result['task_contacts']+result['post_halt_contacts']==result['full_contacts']
        scores.append(result)
    (OUT/'score.json').write_text(json.dumps(scores,indent=2))
    lines=['# 独立进场端点复验','',
        '冻结控制器与判据，两组未见目标扰动及障碍距离，共八个预登记工况。独立性来自进场变化，不把不同种子本身当作证据。外部真值拒绝夹具仍仅用于制动测试。','',
        '| 进场 | 速度 | 拒绝距离 | 实测速率 | 拒绝高度 | 接触帧 | 最终误差 mm | 最终速度 mm/s | 通过 | 复现旧标签 |',
        '|---|---:|---:|---:|---:|---:|---:|---:|---|---|']
    for r in scores:
        lines.append(f"| {r['group']} | {r['speed']:.2f} | {r['distance']:.2f} | {r['measured_speed']:.4f} | {r['refusal_position'][2]:.3f} | {r['full_contacts']} | {r['final_error_m']*1000:.2f} | {r['final_speed_m_s']*1000:.2f} | {r['passed']} | {r['label_reproduced']} |")
    lines+=['',f"已完成评分 {len(scores)}/8。窗口保持期间不增加传感器评分时长；GUI 人工确认另记。",'',
        '按实际测量报告结论；两组进场仍不足以估计总体成功概率。若通过端点变为失败，说明原括区间未跨进场复现，不能调参后仍称冻结版验证。所有距离为中心到障碍 AABB，不是机体表面间隙。']
    (OUT/'REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    for r in scores:print(r['name'],'contact',r['full_contacts'],'pass',r['passed'],'reproduced',r['label_reproduced'],'height',round(r['refusal_position'][2],3))
if __name__=='__main__':main()
