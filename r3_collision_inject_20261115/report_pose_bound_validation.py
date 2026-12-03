import json
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/pose_bound_validation_20261122'
def main():
    rows=json.loads((OUT/'score.json').read_text());n=len(rows)
    positives=sum(r['contact_frames']>0 for r in rows)
    lines=['# 条件姿态包络前瞻验证结果（2026-12-03）','',
        f'已评分 {n}/8。沿用 2026-11-22 预登记条件与源码：一组原先已完成，余下七组恢复运行，未覆盖旧数据或改控制器/门限。', '',
        '| 工况 | 支撑预测界 mm | 实测最大支撑 mm | 姿态越界帧 | 接触帧 | 预测无接触 | 保守拒绝 |',
        '|---|---:|---:|---:|---:|---|---|']
    for r in rows:
        lines.append(f"| {r['case']} | {r['predicted_support_bound_m']*1000:.2f} | {r['actual_max_support_m']*1000:.2f} | {r['pose_box_violation_frames']} | {r['contact_frames']} | {r['predicts_no_contact']} | {r['conservative_rejection']} |")
    lines+=['',f"实际碰撞工况 {positives}/{n}；危险漏判 {sum(r['dangerous_false_clear'] for r in rows)}；保守拒绝 {sum(r['conservative_rejection'] for r in rows)}；姿态集合越界工况 {sum(r['pose_box_violation_frames']>0 for r in rows)}。",'',
        '若实际碰撞为零，检出率的分母为零，不能声称检出率达到 100%，也不能据此确认旧漏判已被前瞻修复。', '',
        '候选界约 326 mm，确实比 433 mm 的任意姿态单箱体界更紧。但姿态跟踪余量及 10 mm 试验碰撞余量尚未理论证明，也不是有效 PhysX contact offset；规则全程仅影子预测，不控制飞机。', '',
        '每组在首拒绝前落盘 pose_prediction_before_brake.json，按逐帧 xyzw 姿态验证 480 步窗口，评分包括任务与停止后 300 帧接触。有限窗口未越界不证明无限时保持。', '',
        '部分自动截图请求继承了旧 vehicle_shots 路径并报保存失败；已保留 stderr，不将失败截图计作证据。接触和姿态是否有效须独立核查。最终 GUI 截图与用户确认另记。', '',
        '下一步应另行预登记靠近成败边界、包含接触正样本的挑战集，冻结候选规则后评价漏判和保守拒绝，不能从当前结果反向挑选只会通过的工况。']
    (OUT/'RESULTS_20261203.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    print(OUT/'RESULTS_20261203.md')
if __name__=='__main__':main()
