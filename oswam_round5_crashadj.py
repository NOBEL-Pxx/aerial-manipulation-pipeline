# -*- coding: utf-8 -*-
"""oswam_round5_crashadj.py -- round5 崩溃校正伴生件（不改冻结件）

为什么需要（如实登记）：
  冻结版 `phase_aggregate` 的分母是「有 data.npz 的 trial 数」（`_body_row` 对缺 data 的目录返回
  None），而 PREREG_round5 §4 要求报 **X/30**。`G1_100` 的 5114/5121/5122/5123 在
  Isaac `physx_manager.reset` 段错误，目录里只有 command.json + console.log，没有 data.npz，
  于是冻结版会打成 9/26——**分母被悄悄缩小**，这正是 Chief/Judger 明确禁止的 8/24 那类错。
  起跑后改冻结件等于重新冻结，故本文件从各 trial 的 data.npz/console.log 现算，出校正读数：
    · 主读数 X/30：crash 记 FAIL 入分母（§6「崩溃记 FAIL」）
    · 副读数 X/n_valid：只在有效 trial 上
    · satB / ratio 中位只在有 diag 的 trial 上算，并显式写 n_valid（crash 不入样本）
    · δpk 敏感性（门 3.8 / 3.9 / 3.95 / 4.0 各剩几个）
  冻结件的 `result_round5.json` 原样保留，本件为验收主读数指针。

用法：python -X utf8 oswam_round5_crashadj.py
"""
import importlib.util
import json
import re
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("r5", str(BASE / "oswam_round5_closedloop.py"))
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

CRASH_PAT = re.compile(r"access violation|Windows fatal exception", re.IGNORECASE)


def _crash_reason(d: Path):
    """未完成 trial 的原因：段错误 / 超时 / 其他；无迹象则返回 None。"""
    c = d / "console.log"
    if c.exists():
        try:
            txt = c.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            txt = ""
        if CRASH_PAT.search(txt):
            return "isaac_access_violation(physx_manager.reset)"
    return None


def main() -> int:
    arms, crashes = {}, []
    for arm in m.ARMS:
        x_primary = 0          # crash 记 FAIL 入 30 分母
        valid, succ, satB, satA, ratio, bcf = [], [], [], [], [], []
        body, att, dpk = [], [], []
        for s in m.SEEDS:
            d = m.CL / arm / ("seed_%d" % s)
            if not (d / "data.npz").exists():
                why = _crash_reason(d)
                crashes.append({"arm": arm, "seed": s,
                                "reason": why or "incomplete(no data.npz)",
                                "has_console": (d / "console.log").exists()})
                continue
            r = m._body_metrics(d)
            valid.append(s)
            body.append(r["body_dev_mm"]); att.append(r["att_deg"]); dpk.append(r["dpk_N"])
            if r["success"]:
                succ.append(s)
                x_primary += 1
            if (d / "diag.npz").exists():
                ratio.append(m._inject_ratio(d))
                satB.append(m._satB_frac(d))
                satA.append(m._satA_frac(d))
                bcf.append(m._base_clip_frac(d))
        n_valid = len(valid)
        lo30, hi30 = m._wilson(x_primary, len(m.SEEDS))
        lo_v, hi_v = m._wilson(x_primary, n_valid) if n_valid else (None, None)
        arms[arm] = {
            "success_primary": "%d/%d" % (x_primary, len(m.SEEDS)), "x": x_primary,
            "n_denominator": len(m.SEEDS), "wilson95_primary": [lo30, hi30],
            "success_secondary": "%d/%d" % (x_primary, n_valid), "n_valid": n_valid,
            "wilson95_secondary": [lo_v, hi_v],
            "success_seeds": succ, "valid_seeds": valid,
            "gain": m.GAIN.get(arm, 0.0), "clip_v": m.CLIP_V,
            "body_mean": float(np.mean(body)) if body else None,
            "att_mean": float(np.mean(att)) if att else None,
            "dpk_mean": float(np.mean(dpk)) if dpk else None,
            "inject_ratio_median": float(np.median(ratio)) if ratio else None,
            "satA_median": float(np.median(satA)) if satA else None,
            "satB_median": float(np.median(satB)) if satB else None,
            "base_clip_frac_median": float(np.median(bcf)) if bcf else None,
        }

    a0 = arms["A0"]
    for arm, a in arms.items():
        if arm == "A0":
            continue
        a["delta_body_mm"] = (None if a["body_mean"] is None or a0["body_mean"] is None
                              else a["body_mean"] - a0["body_mean"])
        a["delta_att_deg"] = (None if a["att_mean"] is None or a0["att_mean"] is None
                              else a["att_mean"] - a0["att_mean"])
        a["delta_dpk_N"] = (None if a["dpk_mean"] is None or a0["dpk_mean"] is None
                            else a["dpk_mean"] - a0["dpk_mean"])
        a["delta_n_valid"] = a["n_valid"]          # 差值的样本量（各臂不同，G1_100 为 26）

    # crash 记账自检（Judger 要求：应恒为 4 例、全落在 G1_100；多出来的是非段错误未完成件）
    crash_ok = (len(crashes) == 4 and all(c["arm"] == "G1_100" for c in crashes))
    crash_check = {
        "expected": 4, "expected_arm": "G1_100", "actual": len(crashes),
        "ok": crash_ok,
        "by_arm": {arm: sorted(c["seed"] for c in crashes if c["arm"] == arm)
                   for arm in sorted({c["arm"] for c in crashes})} if crashes else {},
        "non_crash_incomplete": [("%s/%d" % (c["arm"], c["seed"]))
                                 for c in crashes if not str(c["reason"]).startswith("isaac_access_violation")],
        "note": ("crash_count != 4 或不全在 G1_100 时必须停下登记，不能当 crash 吞掉"
                 if not crash_ok else "与本块登记一致（G1_100 的 5114/5121/5122/5123）"),
    }

    # δpk 敏感性：只看成功 trial
    sens = {}
    for arm in m.ARMS:
        if arm == "A0":
            continue
        ds = []
        for s in arms[arm]["success_seeds"]:
            ds.append(m._body_metrics(m.CL / arm / ("seed_%d" % s))["dpk_N"])
        if ds:
            sens[arm] = {"n_success": len(ds), "dpk_success_max": float(max(ds)),
                         "dpk_success_min": float(min(ds)),
                         "n_if_gate_4.00": int(sum(1 for v in ds if v <= 4.00)),
                         "n_if_gate_3.95": int(sum(1 for v in ds if v <= 3.95)),
                         "n_if_gate_3.90": int(sum(1 for v in ds if v <= 3.90)),
                         "n_if_gate_3.80": int(sum(1 for v in ds if v <= 3.80))}
    doc = {
        "what": "round5 崩溃校正主读数（X/30 口径；crash 记 FAIL 入分母）",
        "why_separate": ("冻结版 phase_aggregate 用「有 data.npz 的 trial 数」当分母，"
                         "crash trial 无 data.npz 会被排除 → 分母缩小；PREREG §4 要求 X/30。"
                         "起跑后不改冻结件，故本件现算校正读数。"),
        "prereg": {"path": "results/oswam_round5/PREREG_round5.md",
                   "sha256": m._sha256(m.R5 / "PREREG_round5.md")},
        "readings": {
            "primary": "X/30，crash 记 FAIL 入分母（§6「崩溃记 FAIL、不得为重跑提升成功率」）",
            "secondary": "X/n_valid，只在有效 trial 上",
            "satB_sample": "只在有 diag.npz 的 trial 上取中位，n_valid 见各臂",
            "delta": ("delta_body_mm / delta_att_deg / delta_dpk_N = 该臂**有效 trial 的均值** − "
                      "A0 有效 trial 的均值；各臂 n_valid 不同（G1_100 为 26），"
                      "**不是 30 个 seed 的均值**；逐 seed 差见冻结版 result_round5.json 的 delta_vs_A0"),
        },
        "crash_count": len(crashes), "crash_check": crash_check, "crashes": crashes,
        "arms": arms, "dpk_sensitivity": sens,
        "frozen_result_file": {"path": "results/oswam_round5/result_round5.json",
                               "note": "冻结版原样保留；其分母为 n_valid，主读数以本件为准"},
    }
    p = m.R5 / "result_round5_crash_adjusted.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    for arm in m.ARMS:
        a = arms[arm]
        print("%-8s %-6s (n_valid %2d, wilson %s) ratio=%s satB=%s dbody=%s" % (
            arm, a["success_primary"], a["n_valid"],
            "[%.4f,%.4f]" % tuple(a["wilson95_primary"]),
            None if a["inject_ratio_median"] is None else round(a["inject_ratio_median"], 4),
            None if a["satB_median"] is None else round(a["satB_median"], 4),
            None if a.get("delta_body_mm") is None else round(a["delta_body_mm"], 4)))
    print("[CRASH] %d 例: %s" % (len(crashes), sorted(c["arm"] + "/" + str(c["seed"]) for c in crashes)))
    print("[CRASH-CHECK] ok=%s by_arm=%s non_crash_incomplete=%s"
          % (crash_check["ok"], crash_check["by_arm"], crash_check["non_crash_incomplete"]))
    for arm, s in sens.items():
        print("[DPK] %s 成功 %d 例, 4.00→%d, 3.95→%d, 3.90→%d, 3.80→%d (max %.4f)" % (
            arm, s["n_success"], s["n_if_gate_4.00"], s["n_if_gate_3.95"],
            s["n_if_gate_3.90"], s["n_if_gate_3.80"], s["dpk_success_max"]))
    print("[OUT] %s %d B %s" % (p.name, p.stat().st_size, m._sha256(p)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
