# -*- coding: utf-8 -*-
"""analyze_com_ff_ablation.py -- 0.5 三兄弟消融表（从原始 npz 重算，索引修正版）

tick 列布局：0:3=euler(roll,pitch,yaw), 3:6=raw body rate(x,y,z), 6=scale,
7=delta_peak, 8:11=pos(x,y,z)。
修正说明：初版 com_ff_ablation.py 的 metrics() 把 scale/dpk/wz 读错列
（scale 读成 rate_z、dpk 读成 scale）；本脚本从 static.npz/dynamic.npz 原始
序列按正确索引重算，写入 analysis.json（不改动已落盘的 result.json 原始记录）。
"""
import json
import math
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parent / 'results' / 'com_ff_ablation_0p5'
MODES = ['none', 'manual', 'adaptive']
SEEDS = [3606, 3607, 3608]


def metrics(rows, ref_z):
    euler = rows[:, 0:3]
    rate = rows[:, 3:6]
    scale = rows[:, 6]
    dpk = rows[:, 7]
    pos_z = rows[:, 10]
    return dict(roll_rms_deg=float(np.sqrt(np.mean(euler[:, 0] ** 2)) * 180 / math.pi),
                pitch_rms_deg=float(np.sqrt(np.mean(euler[:, 1] ** 2)) * 180 / math.pi),
                attitude_peak_deg=float(np.max(np.linalg.norm(euler[:, 0:2], axis=1)) * 180 / math.pi),
                wz_peak_rad_s=float(abs(rate[:, 2]).max()),
                scale_min=float(scale.min()),
                delta_peak_N=float(dpk.max()),
                saturation_fraction=float((scale < .999).mean()),
                height_error_peak_mm=float(abs(pos_z - ref_z).max() * 1000))


rows = []
for mode in MODES:
    for seed in SEEDS:
        folder = OUT / mode / ('seed_%d' % seed)
        r = json.loads((folder / 'result.json').read_text(encoding='utf-8'))
        st = metrics(np.load(folder / 'static.npz')['data'], r['height'])
        dy = metrics(np.load(folder / 'dynamic.npz')['data'], r['height'])
        gates = dict(scale_min=st['scale_min'] >= .95,
                     raw_body_wz_peak_rad_s=st['wz_peak_rad_s'] < .02,
                     delta_peak_N=st['delta_peak_N'] < 3)
        rows.append(dict(mode=mode, seed=seed, static=st, dynamic=dy,
                         gates=gates, gates_pass=all(gates.values()),
                         verbatim_audit=r['apply_verbatim_audit'],
                         dob=r['dob']))
summary = {}
for mode in MODES:
    rr = [x for x in rows if x['mode'] == mode]
    summary[mode] = dict(
        static_roll_rms_deg=float(np.mean([x['static']['roll_rms_deg'] for x in rr])),
        static_pitch_rms_deg=float(np.mean([x['static']['pitch_rms_deg'] for x in rr])),
        static_attitude_peak_deg=float(np.mean([x['static']['attitude_peak_deg'] for x in rr])),
        static_wz_peak_rad_s=float(np.mean([x['static']['wz_peak_rad_s'] for x in rr])),
        static_scale_min=float(np.mean([x['static']['scale_min'] for x in rr])),
        static_delta_peak_N=float(np.mean([x['static']['delta_peak_N'] for x in rr])),
        static_height_error_peak_mm=float(np.mean([x['static']['height_error_peak_mm'] for x in rr])),
        dynamic_roll_rms_deg=float(np.mean([x['dynamic']['roll_rms_deg'] for x in rr])),
        dynamic_pitch_rms_deg=float(np.mean([x['dynamic']['pitch_rms_deg'] for x in rr])),
        dynamic_attitude_peak_deg=float(np.mean([x['dynamic']['attitude_peak_deg'] for x in rr])),
        gates_pass_all=all(x['gates_pass'] for x in rr))
report = dict(task='0.5 com-ff three-brothers ablation (recomputed, corrected indices)',
              correction='initial metrics() read scale/dpk/wz from wrong columns; '
                         'this file recomputes from raw npz with correct layout '
                         'euler(0:3) rate(3:6) scale(6) dpk(7) pos(8:11)',
              seeds=SEEDS, rows=rows, summary=summary)
(OUT / 'analysis.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps(summary, indent=2))
print('VERDICT:', 'adaptive <= manual (static roll/pitch) =',
      summary['adaptive']['static_roll_rms_deg'] <= summary['manual']['static_roll_rms_deg']
      and summary['adaptive']['static_pitch_rms_deg'] <= summary['manual']['static_pitch_rms_deg'])
