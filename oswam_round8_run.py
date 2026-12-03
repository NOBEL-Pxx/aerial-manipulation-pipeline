# -*- coding: utf-8 -*-
"""oswam_round8_run.py -- round8 驱动：preflight → anchors → 两点标定 → 两臂 30 trials → 配对报告

依据：results/oswam_round8/PREREG_round8.md（20,113 B / C84AFE5B…）
设计要点（预注册写死）：
  · 臂名不变（`R7_H128_S0`），两个 ratio 点用**输出目录** `closed_loop/R7_H128_S0/r075|r120/` 区分，
    结果键为 (arm, ratio_target)；
  · g 显式传参（`OSWAM_G`），惰性取值；每个 trial 的 console 必须同时出现 `weights=` 与 `g=`，
    且 `diag.gain == g*`（A0 的 gain 写死 0.0，排除）；
  · 标定目标取旧臂实测：P1 0.7553077014、P2 1.2061580，容差 ±15%，≤3 次，规则 g←clamp(g·target/r,1/4000,1/8)；
  · 旧先验复用 round5b 已签数据，不重跑；只跑 3 个 anchor。

用法：
  python -X utf8 oswam_round8_run.py preflight
  python -X utf8 oswam_round8_run.py anchors
  python -X utf8 oswam_round8_run.py calibrate p1|p2
  python -X utf8 oswam_round8_run.py final p1|p2
  python -X utf8 oswam_round8_run.py report
"""
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("r8", str(BASE / "oswam_round8_closedloop.py"))
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

R8 = m.R8
ARM = "R7_H128_S0"
CL_R5B = BASE / "results/oswam_round5b/closed_loop"
CAL_DIR = R8 / "calibration"
ANC_DIR = R8 / "anchors"
C_STAR = 1e-3
POINTS = {
    "p1": {"target": 0.7553077014, "init_g": 1.0 / 250, "tag": "r075", "old_arm": "G1B_200",
           "old_dir": CL_R5B / "G1B_200"},
    "p2": {"target": 1.2061580, "init_g": 1.0 / 160, "tag": "r120", "old_arm": "G1B_150",
           "old_dir": CL_R5B / "G1B_150"},
}
MAX_ATTEMPTS, G_MIN, G_MAX = 3, 1.0 / 4000, 1.0 / 8


def _sha(p: Path) -> str:
    import hashlib
    h = hashlib.sha256(); h.update(p.read_bytes()); return h.hexdigest()


def _band(target):
    return (target * 0.85, target * 1.15)


def _check_trial(d: Path, g) -> dict:
    """三证一致：console 里 weights= 与 g=、command.json.g、diag.gain。"""
    out = {"dir": str(d.relative_to(BASE)), "ok": False}
    con = d / "console.log"
    txt = con.read_text(encoding="utf-8", errors="ignore") if con.exists() else ""
    out["console_weights"] = "weights=f8cd285fa186f33e" in txt
    out["console_g"] = ("g=%r" % float(g)) in txt
    cj = d / "command.json"
    out["command_g"] = (json.loads(cj.read_text(encoding="utf-8")).get("g")
                        if cj.exists() else None)
    dz = d / "diag.npz"
    out["diag_gain"] = float(np.load(dz)["gain"]) if dz.exists() else None
    out["g_expected"] = float(g)
    out["ok"] = bool(out["console_weights"] and out["console_g"]
                     and out["command_g"] is not None
                     and abs(out["command_g"] - float(g)) < 1e-12
                     and out["diag_gain"] is not None
                     and abs(out["diag_gain"] - float(g)) < 1e-9)
    return out


def phase_preflight():
    d = R8 / "preflight" / "seed_5101"
    g = 1.0 / 250
    if not (d / "summary.json").exists():
        m._run_trial(ARM, 5101, d, C_STAR, m._ctx_nominal(), g=g)
    chk = _check_trial(d, g)
    (R8 / "preflight" / "check.json").write_text(json.dumps(chk, ensure_ascii=False, indent=2) + "\n",
                                                encoding="utf-8")
    print("[PREFLIGHT] %s" % json.dumps(chk, ensure_ascii=False))
    return 0 if chk["ok"] else 4


def phase_anchors():
    ANC_DIR.mkdir(parents=True, exist_ok=True)
    out = {}
    d = ANC_DIR / "A0_5101"
    if not (d / "summary.json").exists():
        m._run_trial("A0", 5101, d, C_STAR, m._ctx_nominal())
    ref = CL_R5B / "A0" / "seed_5101" / "data.npz"
    out["A0_5101"] = {"sha256": _sha(d / "data.npz") if (d / "data.npz").exists() else None,
                      "ref": _sha(ref), "bit_equal": bool((d / "data.npz").exists()
                                                          and _sha(d / "data.npz") == _sha(ref))}
    # 旧先验两个 anchor：用 round5b 冻结模块（h=16 + 旧权重），只写 anchors/
    spec5 = importlib.util.spec_from_file_location("r5b", str(BASE / "oswam_round5b_closedloop.py"))
    m5 = importlib.util.module_from_spec(spec5); spec5.loader.exec_module(m5)
    for key, arm in (("OLD200_5101", "G1B_200"), ("OLD150_5101", "G1B_150")):
        dd = ANC_DIR / key
        if not (dd / "summary.json").exists():
            m5._run_trial(arm, 5101, dd, C_STAR, m5._ctx_nominal())
        r = CL_R5B / arm / "seed_5101" / "data.npz"
        out[key] = {"sha256": _sha(dd / "data.npz") if (dd / "data.npz").exists() else None,
                    "ref": _sha(r), "bit_equal": bool((dd / "data.npz").exists()
                                                      and _sha(dd / "data.npz") == _sha(r))}
    ok = all(v["bit_equal"] for v in out.values())
    (ANC_DIR / "anchors.json").write_text(
        json.dumps({"anchors": out, "all_bit_equal": ok}, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")
    print("[ANCHOR] %s -> %s" % ({k: v["bit_equal"] for k, v in out.items()},
                                 "PASS" if ok else "ABORT"))
    return 0 if ok else 3


def _cal_attempt(pt, k, g):
    CAL_DIR.mkdir(parents=True, exist_ok=True)
    tgt = POINTS[pt]["target"]
    lo, hi = _band(tgt)
    ratios = []
    for s in (5101, 5102, 5103):
        d = CAL_DIR / ("%s_%d" % (pt, k)) / ("seed_%d" % s)
        if not (d / "summary.json").exists():
            m._run_trial(ARM, s, d, C_STAR, m._ctx_nominal(), g=g, ratio_target=tgt)
        r = m._inject_ratio(d) if (d / "diag.npz").exists() else float("nan")
        ratios.append(r)
        print("[CAL %s #%d] g=%.8f seed=%d ratio=%.6f" % (pt, k, g, s, r), flush=True)
    med = float(np.nanmedian(ratios))
    doc = {"point": pt, "attempt": k, "g": g, "target": tgt, "band": [lo, hi],
           "ratios": [None if x != x else x for x in ratios], "median_ratio": med,
           "in_band": bool(lo <= med <= hi), "ts": time.strftime("%Y-%m-%dT%H:%M:%S")}
    (CAL_DIR / ("%s_attempt_%d.json" % (pt, k))).write_text(
        json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[CAL %s #%d] median=%.6f in_band=%s" % (pt, k, med, doc["in_band"]), flush=True)
    return doc


def phase_calibrate(pt):
    tgt = POINTS[pt]["target"]
    g = POINTS[pt]["init_g"]
    hist = []
    for k in range(1, MAX_ATTEMPTS + 1):
        doc = _cal_attempt(pt, k, g)
        hist.append(doc)
        if doc["in_band"]:
            break
        if k == MAX_ATTEMPTS:
            break
        g = min(max(g * tgt / doc["median_ratio"], G_MIN), G_MAX)
    ok = any(d["in_band"] for d in hist)
    gstar = ([d["g"] for d in hist if d["in_band"]][0] if ok else
             min(hist, key=lambda d: abs(np.log(max(d["median_ratio"], 1e-12) / tgt)))["g"])
    doc = {"point": pt, "g_star": gstar, "in_band": ok,
           "ratio_out_of_band": not ok, "attempts": hist}
    (CAL_DIR / ("%s_summary.json" % pt)).write_text(
        json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[CAL %s] g*=%.8f in_band=%s" % (pt, gstar, ok))
    return 0


def phase_final(pt):
    cs = json.loads((CAL_DIR / ("%s_summary.json" % pt)).read_text(encoding="utf-8"))
    g, tag = cs["g_star"], POINTS[pt]["tag"]
    rows, bad = [], []
    t0 = time.perf_counter()
    for s in m.SEEDS:
        d = R8 / "closed_loop" / ARM / tag / ("seed_%d" % s)
        if not (d / "summary.json").exists():
            m._run_trial(ARM, s, d, C_STAR, m._ctx_nominal(), g=g,
                         ratio_target=POINTS[pt]["target"])
        chk = _check_trial(d, g)
        if not chk["ok"]:
            bad.append(chk)
        b = m._body_metrics(d) if (d / "data.npz").exists() else None
        rows.append({"seed": s, "body": b, "ratio": m._inject_ratio(d) if (d / "diag.npz").exists() else None,
                     "satB": m._satB_frac(d) if (d / "diag.npz").exists() else None,
                     "evidence_ok": chk["ok"]})
        print(json.dumps({"pt": pt, "seed": s, "body": None if b is None else round(b["body_dev_mm"], 3),
                          "dpk": None if b is None else round(b["dpk_N"], 3),
                          "ratio": None if rows[-1]["ratio"] is None else round(rows[-1]["ratio"], 4),
                          "ev_ok": chk["ok"]}, ensure_ascii=False), flush=True)
    doc = {"point": pt, "arm": ARM, "g": g, "ratio_tag": tag, "rows": rows,
           "evidence_failures": bad, "wall_s": time.perf_counter() - t0,
           "weights_sha256": _sha(m.W_FILE), "prior_h": m.PRIOR_H}
    p = R8 / ("final_%s.json" % tag)
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[FINAL %s] %d trials, evidence_fail=%d, wall %.1f min -> %s"
          % (pt, len(rows), len(bad), doc["wall_s"] / 60, p.name))
    return 0 if not bad else 5


def phase_report():
    out = {"task": "OSWAM round8 同注入强度配对（PREREG_round8）",
           "prereg": {"path": "results/oswam_round8/PREREG_round8.md",
                      "sha256": _sha(R8 / "PREREG_round8.md")},
           "weights": {"path": str(m.W_FILE.relative_to(BASE)), "sha256": _sha(m.W_FILE)}, "points": {}}
    for pt, cfg in POINTS.items():
        tag = cfg["tag"]
        cal = json.loads((CAL_DIR / ("%s_summary.json" % pt)).read_text(encoding="utf-8"))
        fin = json.loads((R8 / ("final_%s.json" % tag)).read_text(encoding="utf-8"))
        rows = [r for r in fin["rows"] if r["body"] is not None]
        x = sum(1 for r in rows if r["body"]["success"])
        lo, hi = m._wilson(x, len(m.SEEDS))
        new_b = {r["seed"]: r["body"]["body_dev_mm"] for r in rows}
        new_d = {r["seed"]: r["body"]["dpk_N"] for r in rows}
        old_b, old_d = {}, {}
        for s in m.SEEDS:
            d = cfg["old_dir"] / ("seed_%d" % s)
            if (d / "data.npz").exists():
                mm = m._body_metrics(d)
                old_b[s], old_d[s] = mm["body_dev_mm"], mm["dpk_N"]
        seeds = sorted(set(new_b) & set(old_b))
        db = np.array([new_b[s] - old_b[s] for s in seeds])
        dd = np.array([new_d[s] - old_d[s] for s in seeds])
        sd = float(np.std(db, ddof=1)) if len(db) > 1 else 0.0
        sign_pos = int((db > 0).sum()); sign_neg = int((db < 0).sum())
        ratio_med = float(np.median([r["ratio"] for r in rows if r["ratio"] is not None]))
        old_ratios = [m._inject_ratio(cfg["old_dir"] / ("seed_%d" % s))
                      for s in m.SEEDS if (cfg["old_dir"] / ("seed_%d" % s) / "diag.npz").exists()]
        old_ratio = float(np.median(old_ratios)) if old_ratios else float("nan")
        mism = (ratio_med - old_ratio) / old_ratio
        eligible = bool(abs(mism) <= 0.15)
        body_mean_new = float(np.mean([new_b[s] for s in seeds]))
        dpk_mean_new = float(np.mean([new_d[s] for s in seeds]))
        dpk_mean_old = float(np.mean([old_d[s] for s in seeds]))
        if (db.mean() <= -0.20 and abs(db.mean()) > 2 * sd and dd.mean() <= 0):
            branch = "A"
        elif db.mean() < 0:
            branch = "B+" if dd.mean() > 0.20 else "B±"
        else:
            branch = "C"
        out["points"][pt] = {
            "ratio_target": cfg["target"], "g_star": cal["g_star"], "in_band": cal["in_band"],
            "ratio_new_median": ratio_med, "ratio_old_median": old_ratio,
            "mismatch": mism, "eligible_for_branch": eligible,
            "reason": ("同强度内（|失配|≤15%），具判支资格" if eligible
                       else "跨强度（|失配|>15%）：不具备 A/B/C 判支资格，仅作描述性曲线"),
            "not_for_branch": (not eligible),
            "calibration_trace": [{"k": a["attempt"], "g": a["g"], "median_ratio": a["median_ratio"],
                                   "in_band": a["in_band"]} for a in cal["attempts"]],
            "ratio_g_note": ("低注入段 ratio(g) 强非线性/有分支跳变；本次未进带的原因是标定规则用 "
                             "g<-g*target/r 一步外推、跨过了容差带，可行集未被穷举"
                             if not cal["in_band"] else "本次标定进带"),
            "attempts": len(cal["attempts"]),
            "new": {"success": "%d/%d" % (x, len(m.SEEDS)), "wilson95": [lo, hi],
                    "body_mean": body_mean_new, "dpk_mean": dpk_mean_new},
            "old": {"body_mean": float(np.mean([old_b[s] for s in seeds])), "dpk_mean": dpk_mean_old,
                    "source": str(cfg["old_dir"].relative_to(BASE))},
            "paired": {"n": len(seeds), "body_diff_mean": float(db.mean()), "body_diff_sd": sd,
                       "body_2sd": 2 * sd, "sign_pos": sign_pos, "sign_neg": sign_neg,
                       "dpk_diff_mean": float(dd.mean())},
            "evidence_all_ok": not fin["evidence_failures"],
            "branch_raw": branch,
            "branch": ("C" if branch == "B±" else branch)}
    elig = {k: v for k, v in out["points"].items() if v["eligible_for_branch"]}
    out["deviations"] = [
        {"id": "DV1", "what": "预注册写「CL 加 r075/r120」，实际 CL=R8/closed_loop，"
                              "两点由驱动传 out_dir 区分",
         "impact": "行为等价（目录确为 closed_loop/R7_H128_S0/r075|r120），与预注册字面不一致"},
        {"id": "DV2", "what": "未新造「锚点专用副本」：直接复用 round5b 冻结件（PRIOR_H=16 + "
                              "B7B77754 + g=1/200、1/150）跑 anchor",
         "impact": "两 anchor 逐字节 PASS；round5b 冻结件 SHA 28C1D4CD…，若要求独立副本可另出"},
        {"id": "DV3", "what": "p1 标定三次均未进带，按规则取最近点 g=0.004（|ln(r/target)| 最小）",
         "impact": "p1 判 not_for_branch，仅作描述性曲线；未进带的原因是 g<-g*target/r 一步外推跨过"
                   "容差带（第二次直接跳到 0.01385→3.85），可行集未被穷举"},
        {"id": "DV4", "what": "预注册 §7 的 B 条件写作 m_b<0 ∧ m_p>0，缺 body 显著性的前置；任务定义里 B 要求 "
                              "δpk 配对差 >+0.20 N、C 是「body 无显著差异」。p2 实测 δpk +0.078264 N，字面可落 B±",
         "impact": "按任务定义与 Chief 口径判 C，driver 的 branch_raw=B± 原样并列；两种标签同向"
                   "（都表示无容量优势），差别只在措辞；「B 缺显著性前置」作为预注册缺陷登记"},
        {"id": "DV5", "what": "report 段文本口径按 Chief 更正：删去「同 g 0.29×」（旧先验在 g=0.004 无实测点、"
                              "该比值跨 g 跨跳变），「无可行 g」改为「标定规则跨带、可行集未被穷举」，增列 DV4；"
                              "改动时刻 03:12:05，只涉 report 段文本与 branch_raw/branch 字段",
         "impact": "原报告（03:23:25）由 18,368 B / 4fbf3531… 生成；本文件随后由重出镜像重跑 report 段，"
                   "重出镜像 SHA 与重出时刻见 data_sha_round8.json 的 pins.driver（role）与 "
                   "wall_clock.result_regenerated_at——本文件不自指自身 SHA；"
                   "points 数值与 Judger 从 60 个 data.npz 的独立复算逐位一致"},
        {"id": "DV6", "what": "采集期驱动镜像未在任何日志记录 SHA、盘上旧副本已被覆盖，故「p1 于 03:07:46 启动时"
                              "加载哪一份」不可复现；可证的硬边界是驱动最后写入 03:12:05 早于 p2 首 trial 03:15:42，"
                              "故 p2 与原报告用 18,368 B / 4fbf3531…，p1 早期镜像不可考（详见 driver_versions）",
         "impact": "「报出的冻结 SHA A9A5A0D8…（13,390 B）」不等于采集实际镜像；替代证据（盘上现算）："
                   "60/60 三处一致（command.json.g = console 的 g= = diag.gain）、command.json 七字段与 "
                   "final_r075/final_r120 的 schema 在两点全同、weights 前缀唯一 f8cd285f…"},
    ]
    out["driver_versions"] = {
        "note": "四份镜像的身份与真实执行者；历史三份为硬编码事实，重出镜像不自指，以 "
                "data_sha_round8.json 的 pins.driver（role=reissue）为准",
        "images": [
            {"sha256_prefix": "a9a5a0d8", "full_sha_kept": False, "bytes": 13390,
             "seen": "03:02:09 由 Monitor 现算报出，作为「冻结 SHA」上报",
             "executed_by": "p1（03:07:46 启动）——若该版在启动前未被替换；不可判定"},
            {"sha256": "9635aebc47619140b46d00f99c318a3130323e7fa6e793f1023f2c3afcb420fe",
             "full_sha_kept": True, "bytes": 16397,
             "seen": "03:10:43 Coder 从盘上读取",
             "executed_by": "无阶段可证明执行过；若 03:07:46 前已是该版则被执行的是 p1"},
            {"sha256": "4fbf353190d671bf53d95bf80e28d671de24dc7f35ebfb61a56da882761ca74d",
             "full_sha_kept": True, "bytes": 18368,
             "seen": "03:12:05 写入（mtime）",
             "executed_by": "p2（首 trial command.json mtime 03:15:42）与原报告（03:23:25）"},
            {"sha256": None, "full_sha_kept": "见 pins.driver", "bytes": None,
             "seen": "重出镜像（写入时刻见 wall_clock.result_regenerated_at）",
             "executed_by": "仅用于重出 result 与 manifest；未执行任何 trial"},
        ],
    }
    _p1m = out["points"].get("p1", {}).get("ratio_new_median")
    out["expectations"] = {
        "E1": {"predicted": "同 ratio 下 g_new ≈ g_old/1.25（0.004 / 0.0053）",
               "observed_p1": {"g": 0.004,
                               "ratio_final_median_30trials": _p1m,
                               "ratio_calibration_median": 0.218183603707},
               "old_prior_bracket": {"note": "旧先验在 g=0.004 无实测点；相邻两点为 g=1/300 与 "
                                             "g=1/200（ratio 0.7553077014），其间为 ×11.32 跳变带，"
                                             "0.004 正落在带内",
                                     "ratio_hi": 0.7553077014, "jump_x": 11.32},
               "note": "0.218 与 0.7553 的比值属跨 g、跨跳变，不作「同 g 0.29×」解读；"
                       "0.218 仅可陈述为「介于旧臂跳变区两端之间，同 g 无实测对照」",
               "verdict": "E1 被证伪：g=0.004 实测 ratio 中位 %s，远低于预注册预测的 ≈0.755，"
                          "方向与预注册预测相反" % ("%.12f" % _p1m if _p1m is not None else "n/a")},
        "derived": ["低注入段 ratio(g) 强非线性且有分支跳变（0.0027/0.004/0.0138 → 0.149/0.218/3.85）",
                    "p1 未进带的真实原因是标定规则用 g<-g*target/r 一步外推、跨过了容差带"
                    "（第二次直接跳到 0.01385→3.85），可行集未被穷举；不能写成「健康分支内不存在可行 g」",
                    "round7 的 ‖du‖×1.253 / 方向一致性×1.526 不能外推到低注入段"],
    }
    br = [v["branch"] for v in elig.values()]
    if not elig:
        out["verdict"] = {"branches": {}, "combined": "判据未建立",
                          "text": "无任何点满足同强度资格（|ratio 失配|≤15%），A/B/C 不适用；不硬判"}
    else:
        comb = ("A" if "A" in br else
                "B+" if any(b.startswith("B+") for b in br) else "C")
        out["verdict"] = {"branches": br, "combined": comb,
                          "eligible_points": list(elig),
                          "ineligible_points": [k for k in out["points"] if k not in elig],
                          "note": "combined 只由具判支资格点决定（本文件 %d 点具资格、%d 点 not_for_branch）；"
                                  "不写「双 C」，以免被读成无资格点也参与判支"
                                  % (len(elig), len(out["points"]) - len(elig))}
    p = R8 / "result_round8.json"
    p.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({k: {"g": v["g_star"], "body_diff": round(v["paired"]["body_diff_mean"], 4),
                          "dpk_diff": round(v["paired"]["dpk_diff_mean"], 4),
                          "branch": v["branch"]} for k, v in out["points"].items()},
                     ensure_ascii=False))
    print("[VERDICT] %s" % out["verdict"])
    print("[OUT] result_round8.json %d B %s" % (p.stat().st_size, _sha(p)[:16]))
    return 0


def main() -> int:
    a = sys.argv[1:]
    if not a:
        print(__doc__); return 2
    if a[0] == "preflight":
        return phase_preflight()
    if a[0] == "anchors":
        return phase_anchors()
    if a[0] == "calibrate" and len(a) > 1:
        return phase_calibrate(a[1])
    if a[0] == "final" and len(a) > 1:
        return phase_final(a[1])
    if a[0] == "report":
        return phase_report()
    print("unknown phase", a); return 2


if __name__ == "__main__":
    raise SystemExit(main())
