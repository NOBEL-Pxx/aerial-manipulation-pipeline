# -*- coding: utf-8 -*-
"""oswam_round7_report.py -- round7 独立出表与落支（不碰冻结 runner，不重跑 trial）

为什么单独写：
  冻结的 `oswam_round7_closedloop.py` 与驱动 `oswam_round7_run.py` 已跑完 30 trials，
  但驱动里 `report` 有三处缺陷（`satB_med` NameError、`OLD_DPK` 用了 3.1965 而非已签
  `3.2132562594`、C 分支映射比预注册窄）。按 Chief「冻结件一行不动」的要求，本件从
  `data.npz` / `diag.npz` 现算，判据取 PREREG §8.2 + `PREREG_round7_addendum_1.md` 的 C-1。

口径（写死，与 round5b 已签件一致）：
  · body = max_t ‖pos_t − pos_0‖ × 1000（全程，非 post 窗口）
  · att  = max_t |eul_{t,0:2} − eul_{0,0:2}| × 180/π
  · δpk  = max_t |thr_t − mean(thr[-60:])|（自洽口径；**summary.dpk_N 是原生字段，仅并列登记**）
  · 成功 = body≤20 ∧ att≤3 ∧ δpk≤4 ∧ 无 abort
  · inject_ratio = median_30( median_t(‖du_injected[t,0:5]‖₂)/clip_v )

落支（唯一规则，addendum C-1）：
  最终 X<30 且任一失败 trial 存在四门破门 → **判 C**，无论 Wilson 是否重叠、body 改善多少。
  另：X==30 且 δpk 不升且（Δbody 改善≥1.00 mm 或 satB 降≥0.10）→ A′；其余 → B。

用法：python -X utf8 oswam_round7_report.py
"""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))

R7 = BASE / "results" / "oswam_round7"
CL = R7 / "closed_loop" / "R7_H128_S0"
R5A0 = BASE / "results/oswam_round5/closed_loop/A0"
SEEDS = list(range(5101, 5131))
BODY_MAX, ATT_MAX, DPK_MAX = 20.0, 3.0, 4.0

# 已签参照（只读引用，不重算、不改）
OLD = {"success": "30/30", "delta_body_mean": 1.4494370557, "satB_median": 0.8305555556,
       "dpk_N_mean": 3.2132562594, "ratio_median": 2.1620976679,
       "source": "results/oswam_round5b/result_round5b.json"}
A0_SIGNED = {"success": "30/30", "body_dev_mm_mean": 0.5933048798471302,
             "source": "results/oswam_round5 / round4 同值"}


def _sha(p: Path) -> str:
    h = hashlib.sha256(); h.update(p.read_bytes()); return h.hexdigest()


def _wilson(k, n, z=1.96):
    if n == 0:
        return [None, None]
    p = k / n
    den = 1 + z * z / n
    ctr = (p + z * z / (2 * n)) / den
    hw = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return [max(0.0, ctr - hw), min(1.0, ctr + hw)]


def _metrics(d: Path):
    z = np.load(d / "data.npz")
    A = z["data"] if "data" in z.files else z[list(z.files)[0]]
    pos, eul = A[:, 13:16], A[:, 16:19]
    thr = A[:, 20:24].sum(axis=1)
    body = float(np.linalg.norm(pos - pos[0], axis=1).max() * 1000.0)
    att = float(np.max(np.abs(eul[:, :2] - eul[0, :2])) * 180.0 / np.pi)
    dpk = float(np.max(np.abs(thr - np.mean(thr[-60:]))))
    abort = bool(z["abort"][0]) if "abort" in z.files else False
    ok = (not abort) and body <= BODY_MAX and att <= ATT_MAX and dpk <= DPK_MAX
    return {"body": body, "att": att, "dpk": dpk, "abort": abort, "success": bool(ok)}


def _ratio_satb(d: Path):
    z = np.load(d / "diag.npz")
    di = np.asarray(z["du_injected"], dtype=np.float64)
    if di.ndim == 3:
        di = di[:, 0, :]
    clip = float(z["clip_v"] if "clip_v" in z.files else z["clip_value"])
    ratio = float(np.median(np.linalg.norm(di[:, 0:5], axis=1)) / clip)
    satB = float(np.asarray(z["satB_mask"], dtype=bool).mean()) if "satB_mask" in z.files else None
    return ratio, satB


def main() -> int:
    rows, breaches = [], []
    for s in SEEDS:
        d = CL / ("seed_%d" % s)
        if not (d / "data.npz").exists():
            rows.append({"seed": s, "complete": False})
            continue
        mm = _metrics(d)
        ratio, satB = _ratio_satb(d) if (d / "diag.npz").exists() else (None, None)
        rows.append({"seed": s, "complete": True, **mm, "ratio": ratio, "satB": satB,
                     "data_sha256": _sha(d / "data.npz")})
        if not mm["success"]:
            failed = []
            if mm["dpk"] > DPK_MAX:
                failed.append("dpk>4")
            if mm["body"] > BODY_MAX:
                failed.append("body>20mm")
            if mm["att"] > ATT_MAX:
                failed.append("att>3deg")
            if mm["abort"]:
                failed.append("abort")
            breaches.append({"seed": s, "gates": failed, "dpk": mm["dpk"],
                             "body": mm["body"], "att": mm["att"]})

    done = [r for r in rows if r.get("complete")]
    x = sum(1 for r in done if r["success"])
    lo, hi = _wilson(x, len(SEEDS))
    body = [r["body"] for r in done]
    att = [r["att"] for r in done]
    dpk = [r["dpk"] for r in done]
    ratio = [r["ratio"] for r in done if r["ratio"] is not None]
    satB = [r["satB"] for r in done if r["satB"] is not None]
    body_mean = float(np.mean(body)) if body else None
    delta_body = None if body_mean is None else body_mean - A0_SIGNED["body_dev_mm_mean"]
    dpk_med = float(np.median(dpk)) if dpk else None
    satB_med = float(np.median(satB)) if satB else None
    ratio_med = float(np.median(ratio)) if ratio else None

    dbody_gain = None if delta_body is None else OLD["delta_body_mean"] - delta_body
    satb_drop = None if satB_med is None else OLD["satB_median"] - satB_med
    dpk_not_up = (None if dpk_med is None else bool(dpk_med <= OLD["dpk_N_mean"] + 1e-9))

    # 唯一落支规则（addendum C-1 优先）
    if x < len(SEEDS) and breaches:
        branch = "C 新先验更差或破门"
        text = ("最终 %d/30，且 %d 个失败 trial 存在四门破门（%s）-> 按 addendum C-1 判 C；"
                "需重标定或映射层需改，如实记负结果"
                % (x, len(breaches), "; ".join("%d:%s" % (b["seed"], "+".join(b["gates"]))
                                               for b in breaches[:6])))
    elif x == len(SEEDS) and dpk_not_up and ((dbody_gain or 0) >= 1.00 or (satb_drop or 0) >= 0.10):
        branch = "A′ 边距改善、成功率受天花板限制不可分辨"
        text = "30/30 且 δpk 未升、Δbody 改善 %.4f mm、satB 变化 %.4f" % (dbody_gain, satb_drop)
    else:
        branch = "B 指标提升未迁移到任务层"
        text = ("%d/30（Wilson [%s, %s]），δpk 中位 %s，Δbody 改善 %s、satB 变化 %s -> 未达 A′ 条件"
                % (x, None if lo is None else round(lo, 4), None if hi is None else round(hi, 4),
                   None if dpk_med is None else round(dpk_med, 4),
                   None if dbody_gain is None else round(dbody_gain, 4),
                   None if satb_drop is None else round(satb_drop, 4)))

    doc = {
        "task": "OSWAM round7 闭环迁移验证（PREREG_round7 + addendum_1 C-1）",
        "prereg": {"path": "results/oswam_round7/PREREG_round7.md",
                   "sha256": _sha(R7 / "PREREG_round7.md")},
        "addendum": {"path": "results/oswam_round7/PREREG_round7_addendum_1.md",
                     "sha256": _sha(R7 / "PREREG_round7_addendum_1.md")
                     if (R7 / "PREREG_round7_addendum_1.md").exists() else None,
                     "rule": "C-1：X<30 且任一失败 trial 破门 -> 判 C（唯一落支规则）"},
        "weights": {"path": "results/oswam_round7/weights/weights_h128_s0_round2fmt.npz",
                    "sha256": _sha(R7 / "weights/weights_h128_s0_round2fmt.npz"),
                    "prior_h": 128, "seed": 0},
        "calibration": json.loads((R7 / "calibration/calibration_summary.json").read_text(encoding="utf-8")),
        "anchors": json.loads((R7 / "anchors/anchors.json").read_text(encoding="utf-8")),
        "arm": {"name": "R7_H128_S0", "g": 1.0 / 120, "success": "%d/%d" % (x, len(SEEDS)), "x": x,
                "wilson95": [lo, hi], "n_complete": len(done),
                "body_mean_mm": body_mean, "att_mean_deg": float(np.mean(att)) if att else None,
                "dpk_median_N": dpk_med, "dpk_max_N": float(np.max(dpk)) if dpk else None,
                "ratio_median": ratio_med, "satB_median": satB_med,
                "delta_body_vs_A0": delta_body},
        "references_side_by_side": {"A0": A0_SIGNED, "OLD_prior_g1_120": OLD},
        "comparison": {"delta_body_gain_vs_old_mm": dbody_gain, "satB_drop_vs_old": satb_drop,
                       "dpk_not_up_vs_old": dpk_not_up, "dpk_median_old": OLD["dpk_N_mean"]},
        "gate_breaches": breaches,
        "verdict": {"branch": branch, "text": text},
        "criterion_note": ("δpk 用自洽口径 max|thr−mean(thr[-60:])|；summary.dpk_N 为原始口径"
                           "（含 |u0−scale| 偏移 ≈2.4 N），仅并列登记、不作判据"),
        "no_post_hoc_subset": "任何子集统计只作登记性事实、不作判据",
        "limitations": ["A2 是同分布单步指标、闭环是多步且分布外",
                        "旧先验参照 30/30，成功率上限触顶，原 A 分支算术不可达（D1）",
                        "g 传递依赖模块常量（本轮 g*=1/120 恰等于常量，数据有效；下轮须显式传参）"],
        "honesty": "如实记负结果；不写一步可行/不可行或 OSWAM 无用",
        "trials": rows,
    }
    p = R7 / "result_round7.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"success": doc["arm"]["success"], "wilson": [lo, hi],
                      "body_mean": body_mean, "dpk_med": dpk_med, "ratio": ratio_med,
                      "satB": satB_med, "breaches": len(breaches)}, ensure_ascii=False))
    print("[VERDICT] %s | %s" % (branch, text))
    print("[OUT] result_round7.json %d B %s" % (p.stat().st_size, _sha(p)[:16]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
