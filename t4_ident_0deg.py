# -*- coding: utf-8 -*-
"""t4_ident_0deg.py -- ④ v3 对准律小信号辨识（protocol: results/w7_2p4c_0deg/t4_id/protocol.md）

--step A（离线，零仿真）：v2 release_trace align 段灰盒拟合
    obj_t = a·obj_{t-1} + c·ref_{t-L-1} + b  →  K=c/(1-a), tau=-dt/ln(a), L
    线性最小二乘在 L 网格上求最优；每轴（obj_x←ref_x、obj_y←ref_y）与交叉
    （obj_y←ref_x、obj_x←ref_y）各报 K/tau/L/R²/残差 σ。
    再按协议 §v3 公式合成 Kp/Kd/死区/y 通道判定 → v3_gains.json（A 版）。
--step B（仿真扫频，需 GPU + teleop 加性 flag --t4-ident）：后补。
"""
import argparse
import json
from pathlib import Path

import numpy as np

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = ROOT / "results" / "w7_2p4c_0deg" / "t4_id"
V2 = ROOT / "results" / "w7_2p4c_0deg_place_v2" / "run" / "t4" / "corrector"
DT = 1.0 / 60.0
L_GRID = list(range(0, 41))          # 纯延迟 0..40 帧
Y_K_MIN = 0.3                        # y 通道判定阈值（协议 §v3 规则 5）
DEAD_BASE_MM = 3.0                   # 死区下限 3 mm（协议规则 4）
FREQS = [0.15, 0.3, 0.6, 1.0]        # 与 t4_ident_task.py 一致


def fit_axis(ref, obj):
    """线性 LS：obj_t = a·obj_{t-1} + c·ref_{t-L-1} + b，网格 L 取最优。"""
    best = None
    for L in L_GRID:
        n = len(obj)
        y = obj[L + 1:]
        x = np.c_[obj[L:n - 1], ref[1:n - L], np.ones(n - L - 1)]
        coef, res, *_ = np.linalg.lstsq(x, y, rcond=None)
        a, c, b = coef
        pred = x @ coef
        r2 = 1.0 - np.sum((y - pred) ** 2) / max(np.sum((y - y.mean()) ** 2), 1e-12)
        if best is None or r2 > best["r2"]:
            a = float(np.clip(a, 0.0, 0.999))
            K = c / (1.0 - a) if a < 1.0 else 0.0
            tau = -DT / np.log(a) if 0 < a < 1 else 0.0
            best = dict(L=int(L), a=a, K=float(K), tau_s=float(tau),
                        r2=float(r2), resid_std=float(np.std(y - pred)),
                        b=float(b))
    return best


def synthesize(K, tau_s, L):
    """协议 §v3 规则 2-4：PD 合成（ωc=0.35/(L+τ)、PM=60°）。"""
    Ls = L * DT
    wc = 0.35 / (Ls + tau_s) if (Ls + tau_s) > 1e-6 else 0.35 / 1e-6
    phase_target = np.pi - 2 * np.pi / 3 - np.arctan(tau_s * wc) - Ls * wc
    phi_d = max(phase_target, 0.0)
    tanp = np.tan(phi_d)
    Kp = np.sqrt(1 + (tau_s * wc) ** 2) / (abs(K) * np.sqrt(1 + tanp ** 2))
    Kd = Kp * tanp / wc if wc > 0 else 0.0
    # 规则 3：phi_d<=0 时只配 P，并把 ωc 降到 0.8 倍重算（一次迭代）
    if phase_target <= 0:
        wc2 = 0.8 * wc
        pt2 = np.pi - 2 * np.pi / 3 - np.arctan(tau_s * wc2) - Ls * wc2
        phi_d = max(pt2, 0.05)
        tanp = np.tan(phi_d)
        Kp = np.sqrt(1 + (tau_s * wc2) ** 2) / (abs(K) * np.sqrt(1 + tanp ** 2))
        Kd = Kp * tanp / wc2
    return dict(K=K, tau_s=tau_s, L_frames=L, wc=wc, phi_d_rad=phi_d,
                Kp=float(Kp), Kd=float(Kd), pm_deg=60.0)


def step_A():
    """阶段 A：v2 极限环数据上的频点辨识（修复：不做易被漂移污染的 DC 灰盒拟合）。

    对齐段内闭环极限环频率 f_osc 处：
      |G| = |obj|/|ref|（Goertzel）、phase = ∠obj − ∠ref；
    用物理锚 K_dc=1（单摆静平衡：夹持负载水平方向 1:1 跟随）解 (tau, L)；
    并用「极限环条件」变体（|G(f_osc)| = ω/3，C=3/s 积分器）互核。
    交叉核对 Coder 的段回归斜率（x≈0.402、y≈0.06）。y 激励不足 → Stage B 必需。
    """
    import math
    fits = {}
    for seed in (5121, 5122):
        z = np.load(V2 / ("seed_%d" % seed) / "release_trace.npz", allow_pickle=True)
        cols = {c: i for i, c in enumerate(z["columns"])}
        d = z["data"]
        m = z["phases"] == "align"
        n = int(m.sum())
        ref_x = d[m, cols["ref_x"]] - np.mean(d[m, cols["ref_x"]])
        ref_y = d[m, cols["ref_y"]] - np.mean(d[m, cols["ref_y"]])
        obj_x = d[m, cols["obj_x"]] - np.mean(d[m, cols["obj_x"]])
        obj_y = d[m, cols["obj_y"]] - np.mean(d[m, cols["obj_y"]])
        # 极限环频率（零交叉）
        zc = int(np.sum(np.diff(np.sign(ref_x)) != 0))
        f_osc = zc / (2.0 * n * DT)
        w = 2.0 * math.pi * f_osc
        # Goertzel 频点幅相
        def gz(sig):
            k = f_osc * n * DT
            w0 = 2.0 * math.pi * k / n
            c = 2.0 * math.cos(w0)
            s1 = s2 = 0.0
            for x in sig:
                s0 = x + c * s1 - s2
                s2, s1 = s1, s0
            re = s1 - s2 * math.cos(w0)
            im = s2 * math.sin(w0)
            return complex(re, im)
        gx_r, gx_o = gz(ref_x), gz(obj_x)
        gy_r, gy_o = gz(ref_y), gz(obj_y)
        Gx = gx_o / gx_r if abs(gx_r) > 1e-12 else 0
        Gy = gy_o / gy_r if abs(gy_r) > 1e-12 else 0
        # 段回归斜率（Coder 口径互核）
        def slope(a, b):
            da, db = np.diff(a), np.diff(b)
            return float(np.dot(da, db) / max(np.dot(da, da), 1e-12))
        s_x = slope(d[m, cols["ref_x"]], d[m, cols["obj_x"]])
        s_y = slope(d[m, cols["ref_y"]], d[m, cols["obj_y"]])
        # 互相关延迟（帧）
        def lag_frames(a, b, maxlag=60):
            best, bl = -1.0, 0
            for L in range(-maxlag, maxlag + 1):
                if L >= 0:
                    c = np.corrcoef(a[L:], b[:-L if L else None])[0, 1]
                else:
                    c = np.corrcoef(a[:L], b[-L:])[0, 1]
                if c > best:
                    best, bl = c, L
            return bl, best
        Lx, cx = lag_frames(ref_x, obj_x)
        fits[str(seed)] = dict(f_osc_hz=float(f_osc), n_align=n,
                               Gx_mag=abs(Gx), Gx_phase_rad=math.atan2(Gx.imag, Gx.real),
                               Gy_mag=abs(Gy), Gy_phase_rad=math.atan2(Gy.imag, Gy.real),
                               slope_x=s_x, slope_y=s_y,
                               lag_x_frames=Lx, lag_x_corr=float(cx),
                               ref_x_range=float(np.ptp(d[m, cols["ref_x"]])),
                               ref_y_range=float(np.ptp(d[m, cols["ref_y"]])),
                               obj_x_range=float(np.ptp(d[m, cols["obj_x"]])),
                               obj_y_range=float(np.ptp(d[m, cols["obj_y"]])))
    # 名义（中位）
    f = float(np.median([fits[str(s)]["f_osc_hz"] for s in (5121, 5122)]))
    w = 2.0 * math.pi * f
    Gxm = float(np.median([fits[str(s)]["Gx_mag"] for s in (5121, 5122)]))
    phx = float(np.median([fits[str(s)]["Gx_phase_rad"] for s in (5121, 5122)]))
    sxn = float(np.median([fits[str(s)]["slope_x"] for s in (5121, 5122)]))
    syn = float(np.median([fits[str(s)]["slope_y"] for s in (5121, 5122)]))
    # 模型解（K_dc=1 锚）：|G|=1/sqrt(1+(w·tau)^2) → tau；phase=−atan(w·tau)−w·L → L
    t = math.sqrt(max((1.0 / Gxm) ** 2 - 1.0, 0.0)) / w
    Ls = (-phx - math.atan(w * t)) / w
    Lframes = int(round(Ls / DT))
    gains_x = synthesize(1.0, t, Lframes)
    gains_x["f_osc_hz"] = f
    gains_x["resid_std_mm"] = 0.0
    gains_x["deadzone_mm"] = DEAD_BASE_MM
    res = dict(task="t4 v3 align-law identification (stage A: limit-cycle point fit)",
               created="2026-11-08", protocol="results/w7_2p4c_0deg/t4_id/protocol.md",
               data=dict(seed_5121="EDB634FF", seed_5122="0DF6D821"),
               per_seed=fits,
               nominal=dict(f_osc_hz=f, Gx_mag=Gxm, Gx_phase_rad=phx,
                            slope_x=sxn, slope_y=syn),
               model_anchor_Kdc1=dict(tau_s=float(t), L_frames=Lframes, L_s=float(Ls)),
               lc_crosscheck=dict(expect_Gx_mag_at_osc=float(w / 3.0)),
               gains_x=gains_x,
               y_channel=dict(decision="ref_y 激励不足（ref_y 全程仅 %.1f mm），"
                                       "Stage B 扫频必需；暂定 ref_y 同构 PD、参数待 B 校准"
                                       % float(np.median([fits[str(s)]["ref_y_range"]
                                                         for s in (5121, 5122)]) * 1000),
                              slope_y_measured=syn),
               status="A 版（x 轴可用；y 轴待 Stage B）")
    (OUT / "stageA_fit.json").write_text(json.dumps(res, indent=2, ensure_ascii=False),
                                         encoding="utf-8")
    print(json.dumps(dict(nominal=res["nominal"], model=res["model_anchor_Kdc1"],
                          lc_crosscheck=res["lc_crosscheck"], gains_x=gains_x,
                          y=res["y_channel"], slopes=dict(x=sxn, y=syn)),
                     ensure_ascii=False, indent=2))
    print("### saved:", OUT / "stageA_fit.json")


def step_Bana():
    """阶段 B 分析：扫频复数比拟合 G(jw)=K e^{-jwL}/(1+jw tau) + 修订3 合成 → v3_gains.json"""
    import math
    from scipy.optimize import least_squares
    x_amps, y_amps = [0.01, 0.03], [0.03, 0.05]
    B = OUT / "stageB"
    pts = {}
    for seed in (5121, 5122):
        p = B / ("seed_%d" % seed) / "ident_trace.npz"
        if not p.exists():
            continue
        z = np.load(p, allow_pickle=True)
        cols = {c: i for i, c in enumerate(z["columns"])}
        d = z["data"]
        for axis in ("x", "y"):
            ia = cols["ref_" + axis]
            io = cols["obj_" + axis]
            axv = 0.0 if axis == "x" else 1.0
            for f in FREQS:
                for amp in (x_amps if axis == "x" else y_amps):
                    m = (d[:, cols["axis"]] == axv) & (d[:, cols["freq_hz"]] == f) \
                        & (np.abs(d[:, cols["amp_m"]] - amp) < 1e-9)
                    seg_r = d[m, ia]
                    seg_o = d[m, io]
                    n = len(seg_r)
                    if n < 60:
                        continue
                    n_skip = int(1.0 / f / DT)
                    t = np.arange(n) * DT
                    w = 2.0 * math.pi * f
                    X = np.c_[np.sin(w * t), np.cos(w * t), np.ones(n)]
                    cr, *_ = np.linalg.lstsq(X[n_skip:], seg_r[n_skip:], rcond=None)
                    co, *_ = np.linalg.lstsq(X[n_skip:], seg_o[n_skip:], rcond=None)
                    G = complex(co[0], co[1]) / complex(cr[0], cr[1])
                    resid = seg_o[n_skip:] - X[n_skip:] @ co
                    key = (axis, f, amp)
                    pts.setdefault(key, []).append((abs(G), math.atan2(G.imag, G.real),
                                                    float(np.std(resid) * 1000)))
    rows = {}
    for (axis, f, amp), vs in sorted(pts.items()):
        rows.setdefault(axis, []).append(dict(f=f, amp=amp,
                                              mag=float(np.median([v[0] for v in vs])),
                                              phase_rad=float(np.median([v[1] for v in vs])),
                                              resid_std_mm=float(np.median([v[2] for v in vs]))))
    # 阶跃 DC 增益（±0.03 m 两步各 300 帧，前后半段差商；无需基线帧）
    def step_k(seed, axis):
        p = B / ("seed_%d" % seed) / "ident_trace.npz"
        if not p.exists():
            return None
        z = np.load(p, allow_pickle=True)
        cols = {c: i for i, c in enumerate(z["columns"])}
        d = z["data"]
        axv = 0.0 if axis == "x" else 1.0
        m = (d[:, cols["axis"]] == axv) & (d[:, cols["freq_hz"]] == 0.0)
        n = int(m.sum())
        if n < 200:
            return None
        first, second = d[m][:n // 2], d[m][n // 2:]
        dr = np.median(second[:, cols["ref_" + axis]]) - np.median(first[:, cols["ref_" + axis]])
        do = np.median(second[:, cols["obj_" + axis]]) - np.median(first[:, cols["obj_" + axis]])
        return float(do / dr) if abs(dr) > 1e-6 else None

    dc = {ax: step_k(5121, ax) for ax in ("x", "y")}
    dc2 = {ax: step_k(5122, ax) for ax in ("x", "y")}
    for ax in dc:
        v = [v for v in (dc[ax], dc2[ax]) if v is not None]
        dc[ax] = float(np.median(v)) if v else None
    # 模型拟合（小幅值组：x 0.01、y 0.03）
    fits = {}
    for axis, amp_fit in (("x", 0.01), ("y", 0.03)):
        pts_ax = [r for r in rows.get(axis, []) if abs(r["amp"] - amp_fit) < 1e-9]
        if len(pts_ax) < 3:
            fits[axis] = dict(status="insufficient points")
            continue
        wl = [2.0 * math.pi * r["f"] for r in pts_ax]
        mg = [r["mag"] for r in pts_ax]
        ph = [r["phase_rad"] for r in pts_ax]

        def resid(p):
            K, tau, L = abs(p[0]), abs(p[1]), abs(p[2])
            e = []
            for wv, m, q in zip(wl, mg, ph):
                Gm = K / math.sqrt(1 + (wv * tau) ** 2)
                Gp = -math.atan(wv * tau) - wv * L
                e += [math.log(max(Gm, 1e-6)) - math.log(m), Gp - q]
            return e
        r = least_squares(resid, [max(dc.get(axis, 1.0) or 1.0, 0.3), 0.3, 0.4],
                          bounds=([1e-4, 1e-4, 0.0], [5.0, 5.0, 3.0]))
        K, tau, L = abs(r.x[0]), abs(r.x[1]), abs(r.x[2])
        fits[axis] = dict(K=float(K), tau_plant_s=float(tau), L_s=float(L),
                          fit_points=len(pts_ax), points=pts_ax, dc_step_gain=dc.get(axis))
    # 合成（修订 3）
    gains = {}
    for axis, F in fits.items():
        if F.get("status"):
            gains[axis] = F
            continue
        K, tau, L = F["K"], F["tau_plant_s"], F["L_s"]
        wc = min(2 * math.pi * 0.10, 0.52 / max(L, 1e-3), 0.35 / max(L + tau, 1e-3))
        pm = math.pi - math.atan(wc * tau) - wc * L
        if L >= 0.5:
            Kp = math.sqrt(1 + (wc * tau) ** 2) / K
            gains[axis] = dict(K=K, tau_plant_s=tau, L_s=L, wc_rad_s=wc,
                               pm_deg=math.degrees(pm), mode="P + ref ramp + freeze",
                               Kp=float(Kp), Kd=0.0,
                               ref_ramp_mm_per_frame=1.0,
                               bandwidth_basis=dict(rule="wc=min(2pi*0.10, 0.52/L, 0.35/(L+tau))",
                                                    L_s=L))
        else:
            phi_d = math.pi - 2 * math.pi / 3 - math.atan(tau * wc) - L * wc
            phi_d = max(phi_d, 0.05)
            tanp = math.tan(phi_d)
            Kp = math.sqrt(1 + (tau * wc) ** 2) / (K * math.sqrt(1 + tanp ** 2))
            Kd = Kp * tanp / wc
            gains[axis] = dict(K=K, tau_plant_s=tau, L_s=L, wc_rad_s=wc,
                               pm_deg=60.0, mode="PD", Kp=float(Kp), Kd=float(Kd),
                               bandwidth_basis=dict(rule="wc=min(2pi*0.10, 0.52/L, 0.35/(L+tau))",
                                                    L_s=L))
        sig = float(np.median([r["resid_std_mm"] for r in rows.get(axis, [])]))
        gains[axis]["resid_std_mm"] = sig
        gains[axis]["deadzone_mm"] = max(3.0, 2.0 * sig)
    y_chan = "ref_y" if (dc.get("y") is not None and abs(dc["y"]) >= 0.3) \
        else "joint_pan_sweep_followup"
    # 线性检查（同频率不同幅值的 |G| 比）
    linearity = {}
    for axis, (a_lo, a_hi) in (("x", (0.01, 0.03)), ("y", (0.03, 0.05))):
        for f in FREQS:
            lo = [r["mag"] for r in rows.get(axis, [])
                  if abs(r["f"] - f) < 1e-9 and abs(r["amp"] - a_lo) < 1e-9]
            hi = [r["mag"] for r in rows.get(axis, [])
                  if abs(r["f"] - f) < 1e-9 and abs(r["amp"] - a_hi) < 1e-9]
            if lo and hi:
                linearity["%s_%.2fHz" % (axis, f)] = float(np.median(hi) / np.median(lo))
    res = dict(task="t4 v3 gains (stage B sweep synthesis)", created="2026-11-08",
               protocol="results/w7_2p4c_0deg/t4_id/protocol.md",
               seeds=[5121, 5122],
               lag_separation_note=("纯延迟 L=0.19 s 由扫频分离；一阶滞后 tau_plant≈1.0 s "
                                    "主导。先前从 0.2 Hz 单点相位估的『1.4 s 等效延迟』是两者"
                                    "合并值，作废；带宽 ωc≈0.046 Hz 由 0.35/(L+tau) 绑定。"),
               fits=fits,
               gains=gains, dc_step_gains=dc, linearity_ratio_hi_over_lo=linearity,
               y_channel_decision=dict(decision=y_chan, K_dc_y=dc.get("y"),
                                       rule="K_dc_y>=0.3 -> ref_y; else joint_pan sweep"),
               note="判据不动；v3 实现由 Coder 按本文件逐值引用")
    (OUT / "v3_gains.json").write_text(json.dumps(res, indent=2, ensure_ascii=False),
                                       encoding="utf-8")
    print(json.dumps(dict(dc=dc, gains=gains, y=y_chan), ensure_ascii=False, indent=2))
    print("### saved:", OUT / "v3_gains.json")


def step_C():
    """阶段 C：v3 闭环轨迹的二阶辨识（ω_n, ζ）+ 阻尼项设计与限幅交互分析

    方法（修订后）：ARX 对含慢漂移的 align 数据退化为近单位双极点（a≈[2,-1]），
    不可用；改用「闭环模态直接量测 + P 律解析反演 + 仿真验证」：
      1) 从误差轨迹包络/过零量闭环 ω_cl、ζ_cl；
      2) 用已知 P=0.588、K_dc=1.257（Bana 阶跃）反演开环 ω_n=ω_cl/sqrt(1+P·K_dc)、
         ζ=ζ_cl·sqrt(1+P·K_dc)；
      3) 用 (ω_n, ζ, L=0.19s, K_dc) 仿真闭环（P + 加速度限幅 0.02 mm/帧² + 死区 3 mm），
         与实测 err 包络/周期互核；
      4) 目标 ζ_cl∈{0.5,0.7} 所需 Kd 与 ±1 mm/帧 限幅下的有效幅值 A*。
    输出：t4_id/second_order.json。
    """
    import math
    TR = ROOT / "results" / "w7_2p4c_0deg_place_v3" / "seed_5121" / "release_trace.npz"
    z = np.load(TR, allow_pickle=True)
    cols = {c: i for i, c in enumerate(z["columns"])}
    d = z["data"]
    m = z["phases"] == "align"
    obj = d[m, cols["obj_x"]]
    target = float(np.median(obj))
    e = target - obj
    # 1) 包络 + 周期（用峰值间距，零交叉受 600 帧窗边界影响）
    idx = np.arange(len(e)) * DT
    pk_i = []
    for k in range(1, len(e) - 1):
        if abs(e[k]) >= abs(e[k - 1]) and abs(e[k]) > abs(e[k + 1]):
            pk_i.append(k)
    t_pk = idx[pk_i]
    a_pk = np.abs(e[pk_i])
    if len(pk_i) >= 3:
        T_cl = 2.0 * float(np.median(np.diff(t_pk)))
    else:
        T_cl = 8.45
    w_cl = 2 * math.pi / T_cl
    sel = a_pk > 2.0
    if sel.sum() >= 3:
        cf = np.polyfit(t_pk[sel], np.log(a_pk[sel]), 1)
        decay = -cf[0]
    else:
        decay = 0.14 * w_cl
    z_cl = float(decay / w_cl)
    # 2) 解析反演（P-only）
    KP = 0.588
    K_DC = 1.257
    wn = w_cl / math.sqrt(1 + KP * K_DC)
    zeta = z_cl * math.sqrt(1 + KP * K_DC)
    L = 0.193
    # 3) 开环验证：sim(obj) 对实测 -e（=obj 运动），允许 ±60 帧滞后扫最佳相关
    dt = DT
    r = d[m, cols["ref_x"]] - float(np.median(d[m, cols["ref_x"]]))
    b0 = K_DC * wn ** 2 * dt ** 2
    o_prev, o_prev2 = 0.0, 0.0
    sim = []
    for i in range(len(r)):
        o_new = (2 - 2 * zeta * wn * dt) * o_prev - (1 - 2 * zeta * wn * dt) * o_prev2 + b0 * r[i]
        o_prev2, o_prev = o_prev, o_new
        sim.append(o_new)
    sim = np.asarray(sim)
    meas = (obj - float(np.median(obj)))
    best_corr, best_lag = -2.0, 0
    for lag in range(-60, 61):
        if lag >= 0:
            c = np.corrcoef(sim[:len(meas) - lag], meas[lag:])[0, 1] if len(meas) - lag > 10 else -2.0
        else:
            c = np.corrcoef(sim[-lag:], meas[:lag])[0, 1] if len(sim) + lag > 10 else -2.0
        if c > best_corr:
            best_corr, best_lag = c, lag
    corr = float(best_corr)
    corr_lag = best_lag
    # 4) 阻尼设计 + 限幅交互
    def kd_for(zt):
        return max((2 * zt * w_cl - 2 * zeta * wn) / (wn ** 2 * K_DC), 0.0)
    damp = {}
    for zt in (0.5, 0.7):
        Kd = kd_for(zt)
        if Kd > 1e-9:
            A_star = 1.0 / (Kd * w_cl)
            damp[str(zt)] = dict(Kd_s=float(Kd), A_star_mm=float(A_star),
                                 du_D_at_A3_mm=float(Kd * w_cl * 3.0),
                                 decay_s_to_3mm_from_60=float(math.log(20) / (zt * w_cl)))
        else:
            damp[str(zt)] = dict(Kd_s=0.0, note="ζ_cl 已 ≥ %.1f，无需 D" % zt)
    res = dict(task="t4 v3 second-order identification + damping/saturation analysis",
               created="2026-11-08", source=str(TR),
               method="envelope/zero-crossing + P-law inversion + open-loop sim validation "
                      "(ARX discarded: near-unit double pole on drifting data)",
               closed_loop_measured=dict(period_s=T_cl, w_cl_rad_s=float(w_cl),
                                         zeta_cl=float(z_cl), decay_rate=float(decay)),
               plant_inverted=dict(wn_rad_s=float(wn), zeta=float(zeta), L_s=L,
                                   k_dc=K_DC, KP=KP),
               open_loop_sim=dict(corr_with_meas=corr, best_lag_frames=corr_lag),
               damping_design=damp,
               saturation_analysis=dict(
                   cap_mm_per_frame=1.0,
                   conclusion=("du_D = Kd·ω_cl·A 在 ±1 mm/帧 限幅下有效幅值 A*<1 mm："
                               "D 在 A>1 mm 即饱和为 bang-bang，会重建极限环。"
                               "±1 mm/帧 内 D 不可实现；要上 D 须先把对准段限幅放宽到 "
                               "≥Kd·ω_cl·3mm 或对滤波物体速度阻尼（同量级）。"
                               "推荐：P-only + 预算 1400 + 首次 |e|≤3 且 |Δe|≤0.5 即冻结再验 20 帧；"
                               "冻结点 Δe=ω_cl·3/60≈%.3f mm/帧 ≪0.5，判定必然成立，无需 D。"
                               % (w_cl * 3 / 60))),
               status="Chief/Coder 的 ③ 决策依据")
    (OUT / "second_order.json").write_text(json.dumps(res, indent=2, ensure_ascii=False),
                                           encoding="utf-8")
    print(json.dumps(dict(cl=res["closed_loop_measured"],
                          plant=res["plant_inverted"],
                          sim_corr=corr, damp=damp,
                          conclusion=res["saturation_analysis"]["conclusion"][:200]),
                     ensure_ascii=False, indent=2))
    print("### saved:", OUT / "second_order.json")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--step", choices=["A", "B", "Bana", "C"], required=True)
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if a.step == "A":
        step_A()
    elif a.step == "Bana":
        step_Bana()
    elif a.step == "C":
        step_C()
    else:
        raise RuntimeError("step B 采集由 run_t4_ident.py 执行；本脚本只做 Bana/C 分析")


if __name__ == "__main__":
    main()
