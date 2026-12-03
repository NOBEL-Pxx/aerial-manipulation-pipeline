# -*- coding: utf-8 -*-
"""oswam_round7_run.py -- round7 闭环迁移验证的驱动（anchor → 标定 → 30 trials → 结果）

依据：results/oswam_round7/PREREG_round7.md（19,181 B / DADADD9C…）
runner 只改过三处（W_FILE / PRIOR_H=128 / GAIN 表），本驱动不改 runner 的注入逻辑：
  · 通过 `m.GAIN[ARM] = g` 在内存里设标定出的增益（runner 照原样读 GAIN）；
  · 三段顺序：① 两个 anchor（A0/5101 与旧先验 1/120/5101，均逐字节比对已签件）
              ② inject_ratio 标定（目标 2.16，带 [1.836, 2.484]，≤3 次，公式 g←clamp(g·2.16/r,1/2000,1/8)）
              ③ 最终 30 trials（seeds 5101–5130，g=g*，标定 trial 不计入）
  · 标定 trial 落 `calibration/cal_k/`，最终 30 落 `closed_loop/R7_H128_S0/`。

用法：
  python -X utf8 oswam_round7_run.py anchors
  python -X utf8 oswam_round7_run.py calibrate
  python -X utf8 oswam_round7_run.py final
  python -X utf8 oswam_round7_run.py report
"""
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("r7", str(BASE / "oswam_round7_closedloop.py"))
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

R7 = m.R7
CL_R5B = BASE / "results/oswam_round5b/closed_loop"
R5 = BASE / "results/oswam_round5"
CAL_DIR = R7 / "calibration"
ANC_DIR = R7 / "anchors"
ARM = "R7_H128_S0"
TARGET, BAND = 2.16, (1.836, 2.484)
CAL_SEEDS = (5101, 5102, 5103)
MAX_ATTEMPTS = 3
G_MIN, G_MAX = 1.0 / 2000, 1.0 / 8
C_STAR = 1e-3


def _sha(p: Path) -> str:
    import hashlib
    h = hashlib.sha256(); h.update(p.read_bytes()); return h.hexdigest()


def _cstar():
    return float(json.loads((m.R3 / "lambda_curve.json").read_text(encoding="utf-8"))["selected_c"])


def _ratio_of(d: Path) -> float:
    return m._inject_ratio(d)


def phase_anchors():
    """两个 anchor：A0/5101 与旧先验 G1B_120/5101（旧先验用 round5b 的冻结 runner 复跑）。"""
    ANC_DIR.mkdir(parents=True, exist_ok=True)
    out = {}
    # A0 anchor
    d = ANC_DIR / "A0_5101"
    r = m._run_trial("A0", 5101, d, _cstar(), m._ctx_nominal()) if not (d / "summary.json").exists() \
        else {"complete": True, "reused": True}
    ref = CL_R5B / "A0" / "seed_5101" / "data.npz"
    out["A0_5101"] = {"dir": str(d.relative_to(BASE)), "complete": bool(r.get("complete")),
                      "sha256": _sha(d / "data.npz") if (d / "data.npz").exists() else None,
                      "ref": str(ref.relative_to(BASE)), "ref_sha256": _sha(ref),
                      "bytes": (d / "data.npz").stat().st_size if (d / "data.npz").exists() else None,
                      "ref_bytes": ref.stat().st_size,
                      "bit_equal": bool((d / "data.npz").exists() and _sha(d / "data.npz") == _sha(ref))}
    # 旧先验 anchor：用 round5b 冻结 runner（h=16 + 旧权重 + g=1/120）
    spec5 = importlib.util.spec_from_file_location("r5b", str(BASE / "oswam_round5b_closedloop.py"))
    m5 = importlib.util.module_from_spec(spec5); spec5.loader.exec_module(m5)
    d2 = ANC_DIR / "OLD120_5101"
    if not (d2 / "summary.json").exists():
        r2 = m5._run_trial("G1B_120", 5101, d2, _cstar(), m5._ctx_nominal())
    else:
        r2 = {"complete": True, "reused": True}
    ref2 = CL_R5B / "G1B_120" / "seed_5101" / "data.npz"
    out["OLD120_5101"] = {"dir": str(d2.relative_to(BASE)), "complete": bool(r2.get("complete")),
                          "sha256": _sha(d2 / "data.npz") if (d2 / "data.npz").exists() else None,
                          "ref": str(ref2.relative_to(BASE)), "ref_sha256": _sha(ref2),
                          "bit_equal": bool((d2 / "data.npz").exists() and _sha(d2 / "data.npz") == _sha(ref2))}
    ok = out["A0_5101"]["bit_equal"] and out["OLD120_5101"]["bit_equal"]
    doc = {"anchors": out, "both_bit_equal": ok,
           "note": "任一不等 -> 整块作废并停（PREREG §6）"}
    (ANC_DIR / "anchors.json").write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n",
                                          encoding="utf-8")
    print("[ANCHOR] A0 bit_equal=%s | OLD120 bit_equal=%s -> %s"
          % (out["A0_5101"]["bit_equal"], out["OLD120_5101"]["bit_equal"],
             "PASS" if ok else "ABORT"))
    return 0 if ok else 3


def _run_cal_attempt(k, g):
    CAL_DIR.mkdir(parents=True, exist_ok=True)
    ratios, rows = [], []
    for s in CAL_SEEDS:
        d = CAL_DIR / ("cal_%d" % k) / ("seed_%d" % s)
        r = m._run_trial(ARM, s, d, _cstar(), m._ctx_nominal())
        rr = _ratio_of(d) if (d / "summary.json").exists() else float("nan")
        ratios.append(rr)
        rows.append({"seed": s, "complete": bool(r.get("complete")), "ratio": rr})
        print("[CAL %d] g=%.8f seed=%d ratio=%.6f in_band=%s"
              % (k, g, s, rr, BAND[0] <= rr <= BAND[1]), flush=True)
    med = float(np.nanmedian(ratios))
    doc = {"attempt": k, "g": g, "target": TARGET, "band": list(BAND),
           "trials": rows, "median_ratio": med, "in_band": bool(BAND[0] <= med <= BAND[1]),
           "ts": time.strftime("%Y-%m-%dT%H:%M:%S")}
    p = CAL_DIR / ("attempt_%d.json" % k)
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return doc


def phase_calibrate():
    g = m.GAIN[ARM]
    hist = []
    for k in range(1, MAX_ATTEMPTS + 1):
        doc = _run_cal_attempt(k, g)
        hist.append(doc)
        print("[CAL %d] median=%.6f in_band=%s" % (k, doc["median_ratio"], doc["in_band"]), flush=True)
        if doc["in_band"]:
            break
        if k == MAX_ATTEMPTS:
            break
        r = doc["median_ratio"]
        g = min(max(g * TARGET / r, G_MIN), G_MAX)
    ok = any(d["in_band"] for d in hist)
    if ok:
        gstar = [d["g"] for d in hist if d["in_band"]][0]
    else:
        gstar = min(hist, key=lambda d: abs(np.log(max(d["median_ratio"], 1e-12) / TARGET)))["g"]
    doc = {"g_star": gstar, "in_band": ok, "attempts": hist,
           "ratio_out_of_band": (not ok),
           "rule": "g <- clamp(g * 2.16 / r, 1/2000, 1/8); <=3 attempts; 最近点兜底"}
    (CAL_DIR / "calibration_summary.json").write_text(
        json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[CAL] g*=%.8f in_band=%s ratio_out_of_band=%s" % (gstar, ok, not ok))
    return 0


def phase_final():
    cs = json.loads((CAL_DIR / "calibration_summary.json").read_text(encoding="utf-8"))
    g = cs["g_star"]
    m.GAIN[ARM] = g
    t0 = time.perf_counter()
    rows = []
    for s in m.SEEDS:
        d = R7 / "closed_loop" / ARM / ("seed_%d" % s)
        if (d / "summary.json").exists():
            r = {"complete": True, "reused": True, "wall_s": 0.0}
        else:
            r = m._run_trial(ARM, s, d, _cstar(), m._ctx_nominal())
        b = m._body_row(ARM, s) if r.get("complete") else None
        rows.append({"seed": s, "run": r, "body": b,
                     "ratio": _ratio_of(d) if (d / "diag.npz").exists() else None,
                     "satB": m._satB_frac(d) if (d / "diag.npz").exists() else None})
        print(json.dumps({"seed": s, "complete": r.get("complete"),
                          "body": None if b is None else round(b["body_dev_mm"], 3),
                          "success": None if b is None else b["success"],
                          "ratio": None if rows[-1]["ratio"] is None else round(rows[-1]["ratio"], 4)},
                         ensure_ascii=False), flush=True)
    doc = {"arm": ARM, "g_star": g, "rows": rows, "wall_s": time.perf_counter() - t0,
           "weights": {"path": str(m.W_FILE.relative_to(BASE)), "sha256": _sha(m.W_FILE)},
           "prior_h": m.PRIOR_H}
    p = R7 / "final_runs.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[FINAL] %d trials, wall %.1f min -> %s" % (len(rows), doc["wall_s"] / 60, p.name))
    return 0


def phase_report():
    cs = json.loads((CAL_DIR / "calibration_summary.json").read_text(encoding="utf-8"))
    runs = json.loads((R7 / "final_runs.json").read_text(encoding="utf-8"))
    anc = json.loads((ANC_DIR / "anchors.json").read_text(encoding="utf-8"))
    rows = [r for r in runs["rows"] if r["body"] is not None]
    x = sum(1 for r in rows if r["body"]["success"])
    lo, hi = m._wilson(x, len(m.SEEDS))
    a0_rows = []
    for s in m.SEEDS:
        d = R5 / "closed_loop" / "A0" / ("seed_%d" % s)
        if (d / "data.npz").exists():
            a0_rows.append(m._body_metrics(d))
    a0_mean = (float(np.mean([r["body_dev_mm"] for r in a0_rows])) if a0_rows else None)
    body = [r["body"]["body_dev_mm"] for r in rows]
    ratio = [r["ratio"] for r in rows if r["ratio"] is not None]
    satB = [r["satB"] for r in rows if r["satB"] is not None]
    old = {"success": "30/30", "wilson95": m._wilson(30, 30),
           "delta_body_mean": 1.4494370557, "satB_median": 0.8305555556,
           "ratio": 2.1620976679, "source": "results/oswam_round5b/result_round5b.json"}
    doc = {"task": "OSWAM round7 闭环迁移验证（PREREG_round7）",
           "prereg": {"path": "results/oswam_round7/PREREG_round7.md",
                      "sha256": _sha(R7 / "PREREG_round7.md")},
           "weights": {"path": str(m.W_FILE.relative_to(BASE)), "sha256": _sha(m.W_FILE),
                       "prior_h": m.PRIOR_H, "seed": 0},
           "calibration": {"g_star": cs["g_star"], "in_band": cs["in_band"],
                           "ratio_out_of_band": cs["ratio_out_of_band"],
                           "attempts": [{"k": a["attempt"], "g": a["g"],
                                         "median_ratio": a["median_ratio"], "in_band": a["in_band"]}
                                        for a in cs["attempts"]]},
           "anchors": anc["anchors"], "anchors_ok": anc["both_bit_equal"],
           "arm": {"name": ARM, "success": "%d/%d" % (x, len(m.SEEDS)), "x": x,
                   "wilson95": [lo, hi],
                   "body_dev_mm_mean": float(np.mean(body)) if body else None,
                   "ratio_median": float(np.median(ratio)) if ratio else None,
                   "satB_median": float(np.median(satB)) if satB else None,
                   "delta_body_vs_A0": (None if a0_mean is None or not body else
                                        float(np.mean(body)) - a0_mean),
                   "n_valid": len(rows)},
           "references": {"A0": {"success": "30/30", "body_dev_mm_mean": a0_mean,
                                 "source": "results/oswam_round5/closed_loop/A0（复用）"},
                          "OLD120": old},
           "criteria_note": "四门与 Wilson 公式沿用 round5b；本块只改先验权重与标定增益",
           "no_post_hoc_subset": "任何子集统计只作登记性事实、不作判据",
           "honesty": "A2 是同分布单步指标、闭环是多步且分布外；不写一步可行/不可行或 OSWAM 无用"}
    # 判定（预注册 v2：A 不可达，用 A′ 描述性终点 / B / C）
    OLD_DBODY, OLD_SATB, OLD_DPK = 1.4494370557, 0.8305555556, 3.1965
    new_dbody = (None if (a0_mean is None or not body) else float(np.mean(body)) - a0_mean)
    dbody_gain = (None if new_dbody is None else OLD_DBODY - new_dbody)
    satb_drop = (None if satB_med is None else OLD_SATB - satB_med)
    dpk_med_new = (float(np.median([r["body"]["dpk_N"] for r in rows])) if rows else None)
    dpk_not_up = (None if dpk_med_new is None else bool(dpk_med_new <= OLD_DPK + 1e-9))
    a_prime = bool(x == 30 and ((dbody_gain is not None and dbody_gain >= 1.00)
                                or (satb_drop is not None and satb_drop >= 0.10))
                   and dpk_not_up)
    if a_prime:
        branch = "A′ 边距改善、成功率受天花板限制不可分辨"
        text = ("30/30 且 Δbody 改善 %.4f mm、satB 变化 %.4f、δpk 中位 %.4f（未升）-> "
                "边距改善，但旧先验已 30/30，成功率不可分辨（预注册 D1）"
                % (dbody_gain or 0.0, (satb_drop or 0.0), dpk_med_new or 0.0))
    elif x == 0 or (dpk_med_new is not None and dpk_med_new > 4.0):
        branch = "C 新先验更差或破门"
        text = "成功率 %d/30、δpk 中位 %s、body 均值 %s -> 需重标定或映射层需改，如实记负结果" % (
            x, None if dpk_med_new is None else round(dpk_med_new, 3),
            None if not body else round(float(np.mean(body)), 3))
    else:
        branch = "B 指标提升未迁移到任务层"
        text = ("成功率 %d/30（Wilson [%.4f, %.4f]），Δbody 改善 %s mm、satB 降 %s、δpk 中位 %s "
                "-> 未达 A′ 的边距改善条件" % (
                    x, lo, hi, None if dbody_gain is None else round(dbody_gain, 4),
                    None if satb_drop is None else round(satb_drop, 4),
                    None if dpk_med_new is None else round(dpk_med_new, 4)))
    doc["verdict"] = {"branch": branch, "text": text,
                      "a_prime": a_prime, "dbody_gain_mm": dbody_gain,
                      "satb_drop": satb_drop, "dpk_median_new": dpk_med_new,
                      "dpk_not_up": dpk_not_up,
                      "note": "预注册 D1：旧先验 30/30 -> 原 A 分支（Wilson 不重叠且提升≥0.20）算术不可达"}
    p = R7 / "result_round7.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"success": doc["arm"]["success"], "wilson": doc["arm"]["wilson95"],
                      "body_mean": doc["arm"]["body_dev_mm_mean"], "ratio": doc["arm"]["ratio_median"],
                      "satB": doc["arm"]["satB_median"], "g_star": cs["g_star"]}, ensure_ascii=False))
    print("[VERDICT] %s | %s" % (branch, text))
    print("[OUT] result_round7.json %d B %s" % (p.stat().st_size, _sha(p)[:16]))
    return 0


def main() -> int:
    ph = sys.argv[1] if len(sys.argv) > 1 else ""
    tbl = {"anchors": phase_anchors, "calibrate": phase_calibrate,
           "final": phase_final, "report": phase_report}
    if ph not in tbl:
        print(__doc__); return 2
    return tbl[ph]()


if __name__ == "__main__":
    raise SystemExit(main())
