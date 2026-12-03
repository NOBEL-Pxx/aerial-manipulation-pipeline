import json,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/braking_refinement_20261121'
protocol=json.loads((OUT/'PREREG.json').read_text())
assert all(hashlib.sha256((Path(protocol['source'])/n).read_bytes()).hexdigest()==h for n,h in protocol['source_hashes'].items())
scores=json.loads((OUT/'score.json').read_text())
assert len(scores)==6
lines=['# 制动边界距离细化（2026-11-21）','',
'控制器沿用上一轮冻结 source/，未读取后来改动的共享工作区选择器。固定增益、固定锚点、0.2 秒位置命令延迟、3 秒等待及停止后 300 帧物理；仍为外部真值拒绝夹具，不是视觉检测测试。','',
'| 参考速度 m/s | 拒绝阈值 m | 实测速率模 m/s | 完整接触帧 | 最小中心距离 m | 最终位置误差 mm | 最终速度 mm/s | 结果 |',
'|---:|---:|---:|---:|---:|---:|---:|---|']
for r in scores:
    lines.append(f"| {r['reference_speed_m_s']:.2f} | {r['threshold_center_m']:.2f} | {r['actual_speed_m_s']:.4f} | {r['full_contacts']} | {r['min_center_m']:.6f} | {r['final_anchor_error_m']*1000:.2f} | {r['final_speed_m_s']*1000:.2f} | {'通过' if r['passed'] else '不通过'} |")
lines+=['','结合前一轮：','',
'- 0.35 m/s 档：0.40 m 接触失败、0.45 m 通过，形成 0.40–0.45 m 的测试括区间。',
'- 0.70 m/s 档：0.65 m 仍有接触、0.70 m 通过，形成 0.65–0.70 m 的测试括区间。',
'- 这不是对区间内所有点的连续保证，也不是随机化任务成功率；还没有独立重复、风扰或载荷变化。',
'',
'所有距离为中心到障碍 AABB，不是机体表面间隙。净接触传感器记录优先于旧方向性半径代理；本轮没有逐接触碰撞对，不能仅凭 body_contact 名称确定接触的具体物体。',
'',
'完整日志、PREREG.json、score.json、tested_boundary.png 均在本目录。最后一组 v0.35_d0.60 设 GUI hold=900 秒；传感器评分仅计原有停止后 5 秒，不把 GUI 保持时间当作额外验证。人工可视化确认待取得。',
'',
'下一步应在新增进入状态与独立重复下检验这两个括区间，并将“碰撞失败”与“无接触但收敛超限”分开；不能依据这些结果自动调参后仍称冻结版验证。']
(OUT/'REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
acceptance=OUT/'USER_ACCEPTANCE.json'
if acceptance.exists():
    record=json.loads(acceptance.read_text(encoding='utf-8'))
    with (OUT/'REPORT.md').open('a',encoding='utf-8') as stream:
        stream.write('\n人工验收更新：'+record['date']+'，'+record['case']+'，用户确认：“'+record['answer']+'”。此确认不延长传感器评分窗口。\n')
print(OUT/'REPORT.md')
