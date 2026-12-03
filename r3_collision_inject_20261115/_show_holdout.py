import json
from pathlib import Path
R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
rows = json.loads((R / 'results/braking_boundary_holdout_20261120/score.json').read_text(encoding='utf-8'))
for r in rows:
    print(f"{r['case']:12s} v_appr={r['actual_approach_speed_m_s']:.6f} d_meas={r['actual_refusal_center_m']:.4f} "
          f"min_c={r['min_center_m']:.4f} travel={r['actual_refusal_center_m']-r['min_center_m']:.4f} "
          f"task/post={r['task_contacts']}/{r['post_halt_contacts']} full={r['full_contacts']} "
          f"err={r['final_anchor_error_m']:.4f} v_end={r['final_speed_m_s']:.4f}")
print()
for r in rows:
    v = r['actual_approach_speed_m_s']
    thr = 0.2505 + 0.467 * v + v * v / (2 * 2.85)
    print(f"{r['case']:12s} thr@actual_v={thr:.4f} d_meas={r['actual_refusal_center_m']:.4f} "
          f"margin={1e3*(r['actual_refusal_center_m']-thr):+.1f}mm observed={'contact' if r['full_contacts'] else 'clear'}")
