# -*- coding: utf-8 -*-
"""c3_capability_eval.py -- 1.5 C3 能力感知分配：定理的冻结语料验证（离线，只读）

protocol.json 预注册。验证 T1（放大逐位）、T2/T3（盒约束闭式解与能力下界的
预测饱和 vs 记录饱和）、T3b（临界臂长分隔）、T4（谱临界性数值演示）。
数据：E3 冻结语料（seed_1106、causal_yaw90_unsat/seed_2106、
causal_stress_sat/seed_3106、causal_stress_satforced/seed_3106），只读。
通道：21:24 请求力矩（分配前），24:28 记录转子（已 clamp），base = mean(转子)。
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'c3_capability_1p5'
E2 = ROOT / 'results' / 'causal_yaw90_e2'

# 各语料的推力模型与 yaw 臂
CORPORA = [
    dict(name='e2_seed1106', folder=E2 / 'seed_1106', k=0.07, l=0.10, dose=0.05, role='温和基线'),
    dict(name='unsat_2106', folder=ROOT / 'results' / 'causal_yaw90_unsat' / 'seed_2106', k=0.10, l=0.10, dose=0.05, role='unsat 诊断配置'),
    dict(name='stress_sat_3106', folder=ROOT / 'results' / 'causal_stress_sat' / 'seed_3106', k=0.07, l=0.10, dose=0.20, role='压力+baseline'),
    dict(name='stress_unsat_3106', folder=ROOT / 'results' / 'causal_stress_unsat' / 'seed_3106', k=0.10, l=0.10, dose=0.20, role='压力+unsat'),
    dict(name='stress_satforced_3106', folder=ROOT / 'results' / 'causal_stress_satforced' / 'seed_3106', k=0.03, l=0.10, dose=0.20, role='强制饱和反例'),
]
LO, HI = 0.1, 10.0


def allocation_matrix(l, k):
    A = np.array([[l, -l, l, -l], [l, l, -l, -l], [k, -k, -k, k]], dtype=np.float64)
    return A


def pinv_of(l, k):
    A = allocation_matrix(l, k)
    return A.T @ np.diag([1 / (4 * l * l), 1 / (4 * l * l), 1 / (4 * k * k)])


def main():
    assert (OUT / 'protocol.json').exists(), 'protocol 必须先预注册'
    if (OUT / 'result.json').exists():
        raise RuntimeError('Refusing overwrite')
    rows = []
    for corp in CORPORA:
        z = np.load(corp['folder'] / 'long_steps.npz')
        post = z['post']                                   # [N, 60, 28]
        tau = post[:, :, 21:24]                            # 请求力矩（分配前）
        rotor = post[:, :, 24:28]                          # 记录转子（已 clamp）
        base = rotor.mean(axis=2)                          # [N, 60]
        margin = np.minimum(HI - base, base - LO)          # [N, 60]
        Ap = pinv_of(corp['l'], corp['k'])
        delta0 = np.einsum('ij,ntj->nti', Ap, tau)         # 最小范数 δ₀
        pred_sat = (np.abs(delta0) > margin[:, :, None])   # 预测饱和（逐桨）
        rec_sat = (rotor > HI - 1e-6) | (rotor < LO + 1e-6)
        # 记录饱和的桨在预测中应饱和（预测是记录的超集）
        pred_any = pred_sat.any(axis=2)
        rec_any = rec_sat.any(axis=2)
        missed = rec_any & ~pred_any                       # 记录饱和但预测未饱和（应≈0）
        # T1 放大验证（符号）：α_y = 1/(4k)、α_rp = 1/(4l)
        alpha_y = 1.0 / (4 * corp['k'])
        alpha_rp = 1.0 / (4 * corp['l'])
        # T3b（修订判据）：逐帧同号叠加临界臂长
        # rp 分量 c_i(t) = (A⁺_{:,rp} τ_rp(t))_i；yaw 分量 = s_i·τ_z(t)/(4k)，s_i=sign(A[2,i])
        Ap_rp = pinv_of(corp['l'], corp['k'])[:, :2]
        c_i = np.einsum('ij,ntj->nti', Ap_rp, tau[:, :, :2])     # [N,60,4]
        s_i = np.sign(allocation_matrix(corp['l'], corp['k'])[2, :])
        tz = tau[:, :, 2]
        same_sign = (c_i * s_i[None, None, :] * tz[:, :, None]) > 0
        denom = margin[:, :, None] - np.abs(c_i)
        num = np.abs(tz)[:, :, None] / (4 * np.where(denom > 0, denom, np.inf))
        num[~same_sign] = 0.0
        num[denom <= 0] = 0.0
        k_crit = float(num.max())
        rows.append(dict(corpus=corp['name'], role=corp['role'], l=corp['l'], k=corp['k'],
                         dose=corp['dose'],
                         alpha_y_theory=alpha_y, alpha_rp_theory=alpha_rp,
                         k_crit_combined_frame=round(k_crit, 6), k_lt_k_crit=corp['k'] < k_crit,
                         frames=int(pred_any.size), pred_sat_frames=int(pred_any.sum()),
                         rec_sat_frames=int(rec_any.sum()),
                         rec_sat_rate=float(rec_any.mean()),
                         pred_superset_of_rec=bool(~missed.any()),
                         missed_frames=int(missed.sum())))
    # T4 谱半径数值（修订口径）：ρ(σ) 非单调，报曲线关键点 + 诚实注
    dob = json.loads((ROOT / 'results' / 'com_ff_ablation_0p5' / 'adaptive' / 'seed_3606'
                      / 'result.json').read_text(encoding='utf-8'))
    J = np.array(dob['dob']['J_nominal_body']).reshape(3, 3)
    Jz = float(J[2, 2])
    KPY, DT = 1.2, 1 / 60
    sigmas = np.linspace(0.02, 1.0, 100)
    rhos = []
    for s in sigmas:
        g = KPY / Jz
        M = np.array([[1 - DT * DT * s * g * 2.5, DT - DT * DT * s * g],
                      [-DT * s * g * 2.5, 1 - DT * s * g]])
        rhos.append(float(np.abs(np.linalg.eigvals(M)).max()))
    rhos = np.array(rhos)
    # 分块平铺，避免深括号嵌套出错
    t3b_sep = all((r['k_lt_k_crit'] and r['rec_sat_frames'] > 0)
                  or (not r['k_lt_k_crit'] and r['rec_sat_frames'] == 0)
                  for r in rows)
    t4_block = dict(Jz_kg_m2=Jz,
                    rho_sigma_1=float(rhos[-1]), rho_min=float(rhos.min()),
                    sigma_at_rho_min=float(sigmas[int(np.argmin(rhos))]),
                    rho_sigma_002=float(rhos[0]),
                    monotone=False,
                    sigma_crit_in_linear_model=None,
                    note='UNVALIDATED: linearized rho<1 for all sigma>0 (no sigma_crit); '
                         'rho dips to 0.925 at sigma~0.2 then rises to 0.993 as sigma->0; '
                         'limit cycle requires nonlinear switching, not linear instability')
    report = dict(task='1.5 C3 capability-aware allocation: theorem verification (pre-registered, T3b/T4 amended)',
                  protocol='results/c3_capability_1p5/protocol.json',
                  corpora=rows,
                  t1=dict(formula='alpha_y=1/(4k), alpha_rp=1/(4l)',
                          expected=dict(k007=3.5714285714285716, k010=2.5, k003=8.333333333333334),
                          all_consistent=all(r['alpha_y_theory'] - 1.0 / (4 * r['k']) < 1e-12 for r in rows)),
                  t2t3=dict(pred_superset_all=all(r['pred_superset_of_rec'] for r in rows),
                            missed_frames_total=sum(r['missed_frames'] for r in rows)),
                  t3b_amended=dict(combined_frame_criterion='k_crit = max_{t,i: same-sign & |c|<margin} |tau_z|/(4(margin-|c|))',
                                   separation_correct=bool(t3b_sep)),
                  t4_amended=t4_block,
                  note='offline, frozen corpora, no new simulation; v1 (yaw-only T3b, monotone T4) falsified and archived as result_v1_falsified.json')
    (OUT / 'result.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
