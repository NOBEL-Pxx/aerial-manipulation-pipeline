"""Retrospective ablation, NOT a revision of frozen prospective outcomes."""
import json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/rotation_support_ablation_20261122'
OUT.mkdir(exist_ok=False)
scores=json.loads((ROOT/'results/stop_prospective_20261121/score.json').read_text())
radius=math.sqrt(3)*.25
rows=[]
for x in scores:
    p=x['prediction'];available=p['initial_gap_m']-p['corrected_forward_bound_m']-radius
    rows.append(dict(case=x['case'],maximum_cube_support_m=radius,margin_m=available,
        predicts_no_contact=available>0,actual_contact_frames=x['actual']['contacts'],
        false_clear=available>0 and x['actual']['contacts']>0,
        conservative_rejection=available<=0 and x['actual']['contacts']==0))
(OUT/'score.json').write_text(json.dumps(rows,indent=2))
(OUT/'REPORT.md').write_text('# 任意姿态箱体支撑界：回顾消融\n\n'
    '对已核准的 0.5 m 立方体，任意单位法向支撑距离≤sqrt(3)×0.25≈0.433013 m。此为单个源箱体几何上界，不含完整机械臂、碰撞偏置或地图误差，停止前移界本身也仍是经验界。\n\n'
    f"将其与原经验前移界组合，在已看过的八组上，危险漏判 {sum(r['false_clear'] for r in rows)} 次，保守拒绝 {sum(r['conservative_rejection'] for r in rows)} 次；全部 {sum(not r['predicts_no_contact'] for r in rows)}/8 被拒绝。\n\n"
    '这是回顾性消融，不是新的前瞻成绩。零漏判来自拒绝全部工况，没有可用性收益，不能称为优越安全方法。要缩小该几何界，必须用制动前可得信息约束未来姿态，不能偷用制动后的实测最大支撑距离。\n',encoding='utf-8')
print('false clears',sum(r['false_clear'] for r in rows),'conservative rejections',sum(r['conservative_rejection'] for r in rows))
