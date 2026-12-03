# -*- coding: utf-8 -*-
"""oswam_round4_satstats.py -- round4 饱和统计伴生件（只读 diag.npz，只写一个 JSON）

为什么单独存在（如实登记，PREREG_round4 §5 偏差）：
  PREREG §5 要求 `result_round4.json` 每臂聚合 `sat_frac_median`、`du_injected_mean/p95`、
  A0 的 `base_clip_frac`。冻结版 `oswam_round4_closedloop.py`（5C05414C…）的
  `phase_aggregate` 只落了落位/姿态/δpk 与 Wilson，**没有实现这三项**。
  起跑后编辑冻结件等于重新冻结，故不改 runner，改由本伴生脚本从 `diag.npz` 原始数组
  按 §5 写死的口径现算，落 `results/oswam_round4/sat_stats_round4.json`。
  所有输入都是已落盘的数组，Judger 可用同一脚本或任何等价实现逐项复算。

口径（逐字取 PREREG_round4 §5 L106–110，不自创）：
  - 统计列 = joint 0–4（列 5 gripper 恒 0，不入统计）；
  - `du_injected` 的 mean/p95 在 t×j（360×5）上取，再跨 30 trials 报 median；
  - `sat_frac`(per trial) = mean(sat_mask)；`sat_frac_median` = 30 trials 中位数；
  - `sat_mask` 为帧级 any_j(|u_base[t,0,j] + du_injected[t,0,j]| >= clip_value)（preclip 判）；
  - A0：du=0 自然退化，另报 `base_clip_frac` = |u_base| 顶 clip 的帧占比（中位）。

另附三项一致性核对（不改变任何数值）：
  du_injected == gain*du_raw（1e-6）、u_exec0 == clip(u_base[:,0]+du_injected[:,0], ±clip)（1e-6）、
  align_ok 全真（n 与 data.npz 行数一致且 t==0..n-1）。

用法：
  python -X utf8 oswam_round4_satstats.py
"""
import hashlib
import json
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
R4 = BASE / "results" / "oswam_round4"
CL = R4 / "closed_loop"
ARMS = ("A0", "D1", "D2", "D3")
SEEDS = list(range(5101, 5131))
JCOL = slice(0, 5)          # §5：joint 0-4，gripper 列 5 不入统计
BASE_BOUND = 0.02           # u_base 自身的构造界（DU_MAX；脚本 L190 np.clip(tgt, ±DU_MAX)）
BASE_TOL = 1e-6             # v1 教训：npz 里 u_base 是 float32（0.02 -> 0.01999999955），
                            # clip_value 是 float64 的 0.02，直接 >= 会全判假


def _sha(p: Path) -> str:
    h = hashlib.sha256()
    h.update(p.read_bytes())
    return h.hexdigest()


def main() -> int:
    agg, per_trial, files = {}, {}, {}
    for arm in ARMS:
        sats, means, p95s = [], [], []
        absmeans, absp95s, raw_means, raw_p95s, base_clips = [], [], [], [], []
        ok_align = ok_gain = ok_exec = True
        clips, gains = set(), set()
        for s in SEEDS:
            p = CL / arm / ("seed_%d" % s) / "diag.npz"
            d = np.load(p)
            files[str(p.relative_to(BASE)).replace("\\", "/")] = _sha(p)
            clip_v = float(d["clip_value"])
            g = float(d["gain"])
            clips.add(round(clip_v, 4))
            gains.add(round(g, 4))
            ok_align = ok_align and bool(d["align_ok"])

            ub0 = d["u_base"][:, 0, JCOL].astype(np.float64)
            di0 = d["du_injected"][:, 0, JCOL].astype(np.float64)
            dr0 = d["du_raw"][:, 0, JCOL].astype(np.float64)
            sat = d["sat_mask"].astype(bool)   # 冻结件已按 §5 定义落盘，直接用、不重算

            if not np.allclose(d["du_injected"], g * d["du_raw"], atol=1e-6):
                ok_gain = False
            ue = np.asarray(d["u_exec0"], dtype=np.float64)
            # 写死读法：joint 0-4 逐关节 == clip(u_base[t,0]+du_injected[t,0])；列 5 gripper 被强制 0
            ref = np.clip(d["u_base"][:, 0, JCOL] + d["du_injected"][:, 0, JCOL],
                          -clip_v, clip_v)
            if not (np.allclose(ue[:, JCOL], ref, atol=1e-6)
                    and np.allclose(ue[:, 5], 0.0, atol=1e-12)):
                ok_exec = False

            sats.append(float(sat.mean()))
            means.append(float(di0.mean()))
            p95s.append(float(np.percentile(di0, 95)))
            absmean = float(np.abs(di0).mean())
            absp95 = float(np.percentile(np.abs(di0), 95))
            raw_means.append(float(np.abs(dr0).mean()))
            raw_p95s.append(float(np.percentile(np.abs(dr0), 95)))
            absmeans.append(absmean)
            absp95s.append(absp95)
            # base_clip_frac：u_base 自身顶 ±0.02 构造界的帧占比（与注入界 clip_v 无关）。
            # u_base 已是 np.clip(tgt, ±0.02) 的结果，顶到界=挡位前的 P 目标本已超界。
            base_clips.append(float((np.abs(ub0) >= BASE_BOUND - BASE_TOL).any(axis=1).mean()))
            per_trial.setdefault(arm, []).append(
                {"seed": s, "sat_frac": round(sats[-1], 6),
                 "du_inj_mean": round(means[-1], 6), "du_inj_p95": round(p95s[-1], 6),
                 "du_inj_absmean": round(absmean, 6), "du_inj_absp95": round(absp95, 6),
                 "du_raw_absmean": round(raw_means[-1], 6), "du_raw_absp95": round(raw_p95s[-1], 6),
                 "base_clip_frac": round(base_clips[-1], 6)})

        agg[arm] = {
            "n_trials": len(sats),
            "sat_frac_median": round(float(np.median(sats)), 6),
            "sat_frac_min": round(float(min(sats)), 6),
            "sat_frac_max": round(float(max(sats)), 6),
            "du_injected_mean": round(float(np.median(means)), 6),
            "du_injected_p95": round(float(np.median(p95s)), 6),
            "du_injected_absmean": round(float(np.median(absmeans)), 6),
            "du_injected_absp95": round(float(np.median(absp95s)), 6),
            "du_raw_mean": round(float(np.median(raw_means)), 6),
            "du_raw_p95": round(float(np.median(raw_p95s)), 6),
            "base_clip_frac": round(float(np.median(base_clips)), 6),
            "base_clip_bound": BASE_BOUND, "base_clip_tol": BASE_TOL,
            "base_clip_frac_min": round(float(min(base_clips)), 6),
            "base_clip_frac_max": round(float(max(base_clips)), 6),
            "clip_value": sorted(clips), "gain": sorted(gains),
            "align_ok_all": bool(ok_align),
            "du_injected_eq_gain_du_raw": bool(ok_gain),
            "u_exec0_eq_clip": bool(ok_exec),
        }
        print("%s sat_frac_med=%.4f | du_inj signed mean=%.4f p95=%.4f | abs mean=%.4f p95=%.4f "
              "| du_raw abs mean=%.4f p95=%.4f | base_clip med=%.4f [%.4f,%.4f] | align=%s gain=%s exec=%s"
              % (arm, agg[arm]["sat_frac_median"], agg[arm]["du_injected_mean"],
                 agg[arm]["du_injected_p95"], agg[arm]["du_injected_absmean"],
                 agg[arm]["du_injected_absp95"], agg[arm]["du_raw_mean"],
                 agg[arm]["du_raw_p95"], agg[arm]["base_clip_frac"],
                 agg[arm]["base_clip_frac_min"], agg[arm]["base_clip_frac_max"],
                 ok_align, ok_gain, ok_exec))

    doc = {
        "version": "v2",
        "supersedes": {
            "file": "results/oswam_round4/sat_stats_round4.json",
            "sha256": "017C10C56C20605B2EEB76608FA420B6A40FA60472E5F1DF1DE6C93E301C6FEF",
            "reason": ("v1 的 base_clip_frac 全判 0.0000 是 float32 阈值假象：npz 里 u_base 为 "
                       "float32（0.02 -> 0.01999999955），clip_value 为 float64 的 0.02，"
                       "`|u_base| >= clip_value` 恒假；且 v1 错用注入界（D2 是 0.05）当基线界。"
                       "v2 改按 u_base 自身构造界 ±0.02 + 容差 1e-6 判。其余字段与 v1 数值一致。"),
            "superseded_by_judger": "JUDGE_STAGE_R4_SIGNOFF.md §8.3",
        },
        "what": "round4 饱和统计（PREREG_round4 §5 口径；补 result_round4.json 缺的三项）",
        "why_sidecar": ("冻结版 phase_aggregate 未实现 §5 的 sat_frac_median / "
                        "du_injected_mean,p95 / base_clip_frac；起跑后不改冻结件，故独立现算"),
        "source": "results/oswam_round4/closed_loop/{arm}/seed_XXXX/diag.npz",
        "columns": "joint 0-4（gripper 列 5 不入统计）",
        "definitions": {
            "sat_mask": "帧级 any_j(|u_base[t,0,j]+du_injected[t,0,j]| >= clip_value)，preclip 判",
            "sat_frac": "per trial = mean(sat_mask)；sat_frac_median = 30 trials 中位",
            "du_injected_mean/p95": "t×j(360×5) 上取，再跨 30 trials 报 median",
            "base_clip_frac": ("any_j |u_base[t,0,j]| >= 0.02 - 1e-6 的帧占比（中位）；"
                               "u_base 已是 np.clip(tgt, ±0.02)，顶界=挡位前 P 目标本已超界；"
                               "与注入界 clip_value 无关（D2 注入界 0.05 不参与此判）"),
        },
        "arms": agg,
        "per_trial": per_trial,
        "files_sha256": files,
    }
    out = R4 / "sat_stats_round4_v2.json"
    out.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[OUT] %s %d B %s" % (out.name, out.stat().st_size, _sha(out)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
