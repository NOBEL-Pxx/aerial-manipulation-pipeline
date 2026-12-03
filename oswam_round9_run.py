# -*- coding: utf-8 -*-
"""OSWAM round9 驱动（PREREG_round9 + addendum_1）。

用法：
  python -X utf8 oswam_round9_run.py preflight
  python -X utf8 oswam_round9_run.py anchors
  python -X utf8 oswam_round9_run.py calibrate M1|M2|M3|L
  python -X utf8 oswam_round9_run.py final M1|M2|M3|M3B|L
  python -X utf8 oswam_round9_run.py report
"""
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("r9", str(BASE / "oswam_round9_closedloop.py"))
m = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(m)

R9 = m.R9
R8 = m.R8
ARM = "R7_H128_S0"
CAL_DIR = R9 / "calibration"
ANC_DIR = R9 / "anchors"
PF_DIR = R9 / "preflight"
CFG_DIR = R9 / "config"
CFG = json.loads((CFG_DIR / "tail_cap.json").read_text(encoding="utf-8"))
CAP_RAW = float(CFG["cap_raw"])
CAP_INJ = float(CFG["cap_inj_m3b"])
TAIL_Q = float(CFG["tail_q"])
TOL = float(CFG["audit_tol"])

# 预注册与增补（现算校验，不符即停）
PREREG = {
    "PREREG_round9.md":
        "ffb1c6d354a5642bd54b675cb0d09834ee7c859eb2e8c2e42c1a23980af03cc0",
    "PREREG_round9_addendum_1.md":
        "2236a3d44080ede5316ba849850e808afc8eb2186f44b66972d46349e1ebc3ec",
    "PREREG_round9_addendum_2.md":
        "6f0d381fc82b482a0112e657666ea4f5a52df4a996cb90f52f2b55a7e4f97a42",
    "PREREG_round9_addendum_3.md":
        "8c86d1880bbb800c9fe2551f1262b520e6d08bc695a507f8861ed94144a9ba04",
}

M0_DIR = R8 / "closed_loop" / ARM / "r120"        # round8 p2 已签，复用
OLD_DIR = BASE / "results" / "oswam_round5b" / "closed_loop" / "G1B_200"
WEIGHTS_PREFIX = "f8cd285fa186f33e"

TARGET_V1 = json.loads((R8 / "result_round8.json").read_text(encoding="utf-8"))[
    "points"]["p2"]["ratio_new_median"]
TARGET_V2 = 0.7553077014
BAND_V1 = (TARGET_V1 * 0.90, TARGET_V1 * 1.10)
BAND_V2 = (TARGET_V2 * 0.90, TARGET_V2 * 1.10)
MAX_ATT, G_MIN, G_MAX = 5, 1.0 / 4000, 1.0 / 2
L_BRACKET = (0.004, 0.00625)                      # PREREG §5.2（round8 实测两点）

def _mkarm(c_star, target, mode, init_g=None, tail_q=None, cap=None, cap_inj=None,
           bracket=None, tag=None):
    return {"c_star": c_star, "target": target, "mode": mode, "init_g": init_g,
            "tail_q": tail_q, "cap": cap, "cap_inj": cap_inj, "bracket": bracket,
            "dir": tag, "cal_tag": tag, "summary": "%s_summary.json" % tag,
            "gated": False}


# addendum_3（协议修复）：M1/M2 改几何对分，括号取**已实测点**，写独立目录、原记录不动
ADDENDUM3_SHA = "8c86d1880bbb800c9fe2551f1262b520e6d08bc695a507f8861ed94144a9ba04"

ARMS = {
    "M1": _mkarm(1e-2, TARGET_V1, "clamped", 0.00625, tag="M1"),
    "M2": _mkarm(1e-1, TARGET_V1, "clamped", 0.00625, tag="M2"),
    "M3": _mkarm(1e-3, TARGET_V1, "clamped", 0.00625, tail_q=TAIL_Q, cap=CAP_RAW, tag="M3"),
    "L": _mkarm(1e-3, TARGET_V2, "bisect", bracket=(0.004, 0.00625), tag="L"),
    "M3B": _mkarm(1e-3, TARGET_V2, "bisect", cap_inj=CAP_INJ,
                  bracket=(0.004, 0.00625), tag="M3B"),
}
if ADDENDUM3_SHA:
    # 括号端点全部来自原 5 次标定的实测点（addendum_3 §2）
    ARMS["M1_r3"] = _mkarm(1e-2, TARGET_V1, "bisect",
                           bracket=(0.006768710297328009, 0.0125), tag="M1_addendum3")
    ARMS["M2_r3"] = _mkarm(1e-1, TARGET_V1, "bisect",
                           bracket=(0.025, 0.05), tag="M2_addendum3")
SUMMARY = CAL_DIR / "calibration_summary.json"


def _sha(p: Path) -> str:
    import hashlib
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def _band(target):
    return (target * 0.90, target * 1.10)


def _g_of(arm, g=None):
    """跑该臂所用的 (g, c_star, tail_q, cap, cap_inj)。"""
    cfg = ARMS[arm]
    if g is None:
        g = json.loads((CAL_DIR / cfg["summary"]).read_text(encoding="utf-8"))["g_star"]
    return dict(g=float(g), c_star=float(cfg["c_star"]), tail_q=cfg["tail_q"],
                cap=cfg["cap"], cap_inj=cfg["cap_inj"])


def _check_trial(d: Path, k: dict) -> dict:
    """四字段一致：console(c*/weights/g/tail_q/cap) ↔ command.json ↔ diag。"""
    out = {"dir": str(d.relative_to(BASE)).replace("\\", "/"), "ok": False}
    con = d / "console.log"
    txt = con.read_text(encoding="utf-8", errors="ignore") if con.exists() else ""
    cj = d / "command.json"
    cmd = json.loads(cj.read_text(encoding="utf-8")) if cj.exists() else {}
    out["console_weights"] = ("weights=%s" % WEIGHTS_PREFIX) in txt
    out["console_cstar"] = ("c*=%.0e" % k["c_star"]) in txt
    out["console_g"] = ("g=%r" % float(k["g"])) in txt
    cap_show = k["cap"] if k["cap"] is not None else k["cap_inj"]
    cap_dom = "raw" if k["cap"] is not None else ("inj" if k["cap_inj"] is not None else "none")
    out["console_tailq"] = ("tail_q=%s" % ("none" if k["tail_q"] is None else repr(float(k["tail_q"])))) in txt
    out["console_cap"] = ("cap=%s" % ("none" if cap_show is None else "%.17g" % float(cap_show))) in txt
    out["console_capdomain"] = ("cap_domain=%s" % cap_dom) in txt
    out["command_g"] = cmd.get("g")
    out["command_cstar"] = cmd.get("c_star")
    out["command_tailq"] = cmd.get("tail_q")
    out["command_cap"] = cmd.get("cap")
    out["command_cap_inj"] = cmd.get("cap_inj")
    dz = d / "diag.npz"
    if dz.exists():
        z = np.load(dz)
        out["diag_gain"] = float(z["gain"]) if "gain" in z.files else None
        out["diag_cstar"] = float(z["c_star"]) if "c_star" in z.files else None
        out["diag_cap"] = float(z["cap"]) if "cap" in z.files else None
        if "cap_hit" in z.files:
            out["cap_hit_frac"] = float(np.mean(z["cap_hit"]))
        if k["cap_inj"] is not None:
            n = np.linalg.norm(z["du_injected"][:, 0:5], axis=1)
            out["cap_audit_max_over"] = float(max(0.0, n.max() - k["cap_inj"]))
    else:
        out["diag_gain"] = out["diag_cstar"] = out["diag_cap"] = None
    ok = (out["console_weights"] and out["console_cstar"] and out["console_g"]
          and out["console_tailq"] and out["console_cap"] and out["console_capdomain"]
          and out["command_g"] is not None
          and abs(float(out["command_g"]) - float(k["g"])) < 1e-15
          and out["command_cstar"] is not None
          and abs(float(out["command_cstar"]) - float(k["c_star"])) < 1e-15
          and ((out["command_tailq"] is None and k["tail_q"] is None)
               or (out["command_tailq"] is not None and k["tail_q"] is not None
                   and abs(float(out["command_tailq"]) - float(k["tail_q"])) < 1e-15))
          and out["diag_gain"] is not None
          and abs(float(out["diag_gain"]) - float(k["g"])) < 1e-15
          and out["diag_cstar"] is not None
          and abs(float(out["diag_cstar"]) - float(k["c_star"])) < 1e-15)
    if k["cap_inj"] is not None:                  # addendum_1：逐帧 ‖du_inj‖ ≤ cap + 1e-8
        ok = ok and out.get("cap_audit_max_over", 1.0) <= TOL
    out["ok"] = bool(ok)
    return out


def phase_preflight():
    PF_DIR.mkdir(parents=True, exist_ok=True)
    res = {}
    for name, cfg in (("baseline", ARMS["M3"]), ("capped", ARMS["M3"])):
        k = dict(g=0.00625, c_star=cfg["c_star"], tail_q=cfg["tail_q"],
                 cap=cfg["cap"], cap_inj=None)
        if name == "baseline":                     # 无裁剪基线（证明 cap 分支未污染默认路径）
            k["tail_q"], k["cap"] = None, None
        d = PF_DIR / name / "seed_5101"
        if not (d / "summary.json").exists():
            m._run_trial(ARM, 5101, d, k["c_star"], m._ctx_nominal(), g=k["g"],
                         tail_q=k["tail_q"], cap=k["cap"], cap_inj=k["cap_inj"])
        res[name] = _check_trial(d, k)
    ok = all(v["ok"] for v in res.values())
    (PF_DIR / "check.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[PREFLIGHT] baseline_ok=%s capped_ok=%s" % (res["baseline"]["ok"], res["capped"]["ok"]))
    for nm, v in res.items():
        print("[PREFLIGHT %s] cap_hit_frac=%s ev_ok=%s" % (nm, v.get("cap_hit_frac"), v["ok"]))
    return 0 if ok else 4


def phase_anchors():
    ANC_DIR.mkdir(parents=True, exist_ok=True)
    out = {}
    d = ANC_DIR / "A0_5101"
    if not (d / "summary.json").exists():
        m._run_trial("A0", 5101, d, 1e-3, m._ctx_nominal())
    ref = BASE / "results" / "oswam_round5b" / "closed_loop" / "A0" / "seed_5101" / "data.npz"
    out["A0_5101"] = {"sha256": _sha(d / "data.npz"), "ref": _sha(ref),
                      "bit_equal": _sha(d / "data.npz") == _sha(ref)}
    d = ANC_DIR / "M0repro_5101"
    k = dict(g=0.00625, c_star=1e-3, tail_q=None, cap=None, cap_inj=None)
    if not (d / "summary.json").exists():
        m._run_trial(ARM, 5101, d, k["c_star"], m._ctx_nominal(), g=k["g"])
    ref = R8 / "closed_loop" / ARM / "r120" / "seed_5101" / "data.npz"
    out["M0repro_5101"] = {"sha256": _sha(d / "data.npz"), "ref": _sha(ref),
                           "bit_equal": _sha(d / "data.npz") == _sha(ref),
                           "evidence": _check_trial(d, k)}
    ok = all(v["bit_equal"] for v in out.values())
    (ANC_DIR / "anchors.json").write_text(
        json.dumps({"anchors": out, "all_bit_equal": ok}, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")
    print("[ANCHOR] %s -> %s" % ({k2: v["bit_equal"] for k2, v in out.items()},
                                 "PASS" if ok else "ABORT"))
    return 0 if ok else 3


def _cal_attempt(arm, k_idx, g):
    CAL_DIR.mkdir(parents=True, exist_ok=True)
    cfg = ARMS[arm]
    lo, hi = _band(cfg["target"])
    ratios = []
    for s in (5101, 5102, 5103):
        d = CAL_DIR / ("%s_%d" % (cfg["cal_tag"], k_idx)) / ("seed_%d" % s)
        k = dict(g=g, c_star=cfg["c_star"], tail_q=cfg["tail_q"], cap=cfg["cap"],
                 cap_inj=cfg["cap_inj"])
        if not (d / "summary.json").exists():
            m._run_trial(ARM, s, d, k["c_star"], m._ctx_nominal(), g=g,
                         ratio_target=cfg["target"], tail_q=k["tail_q"],
                         cap=k["cap"], cap_inj=k["cap_inj"])
        r = m._inject_ratio(d) if (d / "diag.npz").exists() else float("nan")
        ratios.append(r)
        chk = _check_trial(d, k)
        print("[CAL %s #%d] g=%.8f c*=%g tail_q=%s seed=%d ratio=%.6f ev_ok=%s"
              % (arm, k_idx, g, k["c_star"], k["tail_q"], s, r, chk["ok"]), flush=True)
    med = float(np.nanmedian(ratios))
    doc = {"arm": arm, "attempt": k_idx, "g": g, "c_star": cfg["c_star"],
           "tail_q": cfg["tail_q"], "cap": cfg["cap"], "cap_inj": cfg["cap_inj"],
           "target": cfg["target"], "band": [lo, hi],
           "ratios": [None if x != x else x for x in ratios], "median_ratio": med,
           "in_band": bool(lo <= med <= hi), "ts": time.strftime("%Y-%m-%dT%H:%M:%S")}
    (CAL_DIR / ("%s_attempt_%d.json" % (cfg["cal_tag"], k_idx))).write_text(
        json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[CAL %s #%d] median=%.6f in_band=%s" % (arm, k_idx, med, doc["in_band"]), flush=True)
    return doc


def _write_summary(arm, hist, out_of_band_note=""):
    cfg = ARMS[arm]
    lo, hi = _band(cfg["target"])
    inb = [d for d in hist if d["in_band"]]
    if inb:
        gstar, ok = inb[0]["g"], True
    else:
        gstar = min(hist, key=lambda d: abs(np.log(max(d["median_ratio"], 1e-12) / cfg["target"])))["g"]
        ok = False
    doc = {"arm": arm, "g_star": gstar, "in_band": ok, "out_of_band": not ok,
           "target": cfg["target"], "band": [lo, hi], "c_star": cfg["c_star"],
           "tail_q": cfg["tail_q"], "cap": cfg["cap"], "cap_inj": cfg["cap_inj"],
           "attempts": hist, "note": out_of_band_note}
    (CAL_DIR / cfg["summary"]).write_text(
        json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[CAL %s] g*=%.8f in_band=%s" % (arm, gstar, ok))
    return doc


def phase_calibrate(arm):
    if arm in ("M1_r3", "M2_r3") and not ADDENDUM3_SHA:
        print("[GATE] 增补 3 未落盘（ADDENDUM3_SHA=None），拒绝标定 %s" % arm)
        return 6
    cfg = ARMS[arm]
    hist = []
    if cfg["mode"] == "bisect":
        lo_g, hi_g = cfg["bracket"] or L_BRACKET
        print("[CAL %s] bisect bracket=(%.8f, %.8f)" % (arm, lo_g, hi_g), flush=True)
        for k in range(1, MAX_ATT + 1):
            g = float(np.sqrt(lo_g * hi_g))
            doc = _cal_attempt(arm, k, g)
            hist.append(doc)
            if doc["in_band"]:
                break
            if doc["median_ratio"] < cfg["target"]:
                lo_g = g
            else:
                hi_g = g
    else:
        g = cfg["init_g"]
        for k in range(1, MAX_ATT + 1):
            doc = _cal_attempt(arm, k, g)
            hist.append(doc)
            if doc["in_band"]:
                break
            if k == MAX_ATT:
                break
            step = g * cfg["target"] / doc["median_ratio"]
            g = min(max(step, 0.5 * g), 2.0 * g)
            g = min(max(g, G_MIN), G_MAX)
    _write_summary(arm, hist)
    return 0


def phase_final(arm):
    if arm in ("M1_r3", "M2_r3") and not ADDENDUM3_SHA:
        print("[GATE] 增补 3 未落盘（ADDENDUM3_SHA=None），拒绝采集 %s" % arm)
        return 6
    cfg = ARMS[arm]
    cs = json.loads((CAL_DIR / cfg["summary"]).read_text(encoding="utf-8"))
    k = _g_of(arm, cs["g_star"])
    rows, bad = [], []
    t0 = time.perf_counter()
    for s in m.SEEDS:
        d = R9 / "closed_loop" / cfg["dir"] / ("seed_%d" % s)
        if not (d / "summary.json").exists():
            m._run_trial(ARM, s, d, k["c_star"], m._ctx_nominal(), g=k["g"],
                         ratio_target=cs["target"], tail_q=k["tail_q"],
                         cap=k["cap"], cap_inj=k["cap_inj"])
        chk = _check_trial(d, k)
        if not chk["ok"]:
            bad.append(chk)
        b = m._body_metrics(d) if (d / "data.npz").exists() else None
        rows.append({"seed": s, "body": b,
                     "ratio": m._inject_ratio(d) if (d / "diag.npz").exists() else None,
                     "satB": m._satB_frac(d) if (d / "diag.npz").exists() else None,
                     "evidence_ok": chk["ok"]})
        print(json.dumps({"arm": arm, "seed": s,
                          "body": None if b is None else round(b["body_dev_mm"], 3),
                          "dpk": None if b is None else round(b["dpk_N"], 3),
                          "att": None if b is None else round(b["att_deg"], 3),
                          "ratio": None if rows[-1]["ratio"] is None else round(rows[-1]["ratio"], 4),
                          "ev_ok": chk["ok"]}, ensure_ascii=False), flush=True)
    doc = {"arm": arm, **k, "target": cs["target"], "rows": rows,
           "evidence_failures": bad, "wall_s": time.perf_counter() - t0,
           "weights_sha256": _sha(m.W_FILE), "prior_h": m.PRIOR_H}
    p = R9 / ("final_%s.json" % arm)
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[FINAL %s] %d trials, evidence_fail=%d, wall %.1f min -> %s"
          % (arm, len(rows), len(bad), doc["wall_s"] / 60, p.name))
    return 0 if not bad else 5


def _ref_map(root: Path):
    out = {}
    for s in m.SEEDS:
        d = root / ("seed_%d" % s)
        if (d / "data.npz").exists():
            mm = m._body_metrics(d)
            out[s] = {"body": mm["body_dev_mm"], "dpk": mm["dpk_N"],
                      "att": mm["att_deg"], "success": mm["success"]}
    return out


def _pbinom_two_sided(k, n):
    from math import comb
    if n == 0:
        return 1.0
    p = 0.5
    probs = [comb(n, i) * p ** n for i in range(n + 1)]
    obs = probs[k]
    return float(min(1.0, sum(q for q in probs if q <= obs + 1e-15)))


def _arm_block(arm):
    fin = json.loads((R9 / ("final_%s.json" % arm)).read_text(encoding="utf-8"))
    rows = [r for r in fin["rows"] if r["body"] is not None]
    nb = {r["seed"]: r["body"] for r in rows}
    ch = []
    for r in rows:
        d = R9 / "closed_loop" / arm / ("seed_%d" % r["seed"])
        try:
            z = np.load(d / "diag.npz")
            if "cap_hit" in z.files:
                ch.append(float(np.mean(z["cap_hit"])))
        except Exception:
            pass
    x = sum(1 for r in rows if r["body"]["success"])
    lo, hi = m._wilson(x, len(m.SEEDS))
    rt = [r["ratio"] for r in rows if r["ratio"] is not None]
    sb = [r["satB"] for r in rows if r["satB"] is not None]
    ratio_med = float(np.median(rt)) if rt else float("nan")
    mism = (ratio_med - fin["target"]) / fin["target"]
    b = {
        "arm": arm, "g_star": fin["g"], "c_star": fin["c_star"], "tail_q": fin["tail_q"],
        "cap": fin["cap"], "cap_inj": fin["cap_inj"], "target": fin["target"],
        "ratio_median": ratio_med, "mismatch": mism,
        "eligible_for_branch": bool(abs(mism) <= 0.10),
        "success": "%d/%d" % (x, len(m.SEEDS)), "wilson95": [lo, hi],
        "body_mean": float(np.mean([nb[s]["body_dev_mm"] for s in nb])),
        "body_median": float(np.median([nb[s]["body_dev_mm"] for s in nb])),
        "body_max": float(np.max([nb[s]["body_dev_mm"] for s in nb])),
        "att_mean": float(np.mean([nb[s]["att_deg"] for s in nb])),
        "dpk_mean": float(np.mean([nb[s]["dpk_N"] for s in nb])),
        "dpk_max": float(np.max([nb[s]["dpk_N"] for s in nb])),
        "satB_median": float(np.median(sb)) if sb else None,
        "n_valid": len(rows), "crash": 0, "abort": 0,
        "evidence_failures": len(fin["evidence_failures"]),
    }
    if ch:
        _band_ok = None if arm == "M3B" else bool(0.05 <= float(np.median(ch)) <= 0.15)
        b["cap_hit"] = {"min": min(ch), "median": float(np.median(ch)), "max": max(ch),
                        "audit": ("M3b 不设 cap_hit 带（addendum_2：投影不作判据，只作机制核对）"
                                  if arm == "M3B" else
                                  "arm_level_median（addendum_2：∈[0.05,0.15]）"),
                        "in_audit_band": _band_ok}
    b["_nb"] = nb
    return b


def _paired(nb, ref):
    seeds = sorted(set(nb) & set(ref))
    db = np.array([nb[s]["body_dev_mm"] - ref[s]["body"] for s in seeds])
    dd = np.array([nb[s]["dpk_N"] - ref[s]["dpk"] for s in seeds])
    da = np.array([nb[s]["att_deg"] - ref[s]["att"] for s in seeds])
    sd = float(np.std(db, ddof=1)) if len(db) > 1 else 0.0
    return {"n": len(seeds), "body_diff_mean": float(db.mean()), "body_diff_sd": sd,
            "body_2sd": 2 * sd, "sign_pos": int((db > 0).sum()),
            "sign_neg": int((db < 0).sum()),
            "p_binom_two_sided": _pbinom_two_sided(int((db < 0).sum()), len(db)) if len(db) else 1.0,
            "dpk_diff_mean": float(dd.mean()), "att_diff_mean": float(da.mean())}


def _branch(pr, arm_ok):
    """PREREG §8.1/§8.2：A → B → C，先命中先落。"""
    if not arm_ok:
        return {"branch": None, "text": "该臂不具判支资格（|失配|>10%），只作描述"}
    mb, mp = pr["body_diff_mean"], pr["dpk_diff_mean"]
    if mb <= -0.20 and abs(mb) > pr["body_2sd"] and mp <= 0.20:
        return {"branch": "A", "text": "body 显著降且 δpk 未升"}
    if mb < 0 and mp > 0.20:
        return {"branch": "B", "text": "body 降但 δpk 显著升（权衡）"}
    return {"branch": "C", "text": "body 无可分辨改善"}


def phase_report():
    m0 = _ref_map(R8 / "closed_loop" / ARM / "r120")
    old = _ref_map(OLD_DIR)
    out = {"task": "OSWAM round9 映射层修复（PREREG_round9 + addendum_1 + addendum_2）",
           "prereg": {k: {"path": "results/oswam_round9/" + k, "sha256": v}
                      for k, v in PREREG.items()},
           "weights": {"path": str(m.W_FILE.relative_to(BASE)), "sha256": _sha(m.W_FILE)},
           "cap_config": {"path": "results/oswam_round9/config/tail_cap.json", "sha256": _sha(CFG_DIR / "tail_cap.json"),
                          "cap_raw": CAP_RAW, "cap_inj_m3b": CAP_INJ, "tail_q": TAIL_Q, "tol": TOL},
           "arms": {}}
    for arm in ("M1", "M2", "M3", "L", "M3B"):
        out["arms"][arm] = _arm_block(arm)
    if ADDENDUM3_SHA:                                  # addendum_3：协议修复后的重标定臂
        for arm in ("M1_r3", "M2_r3"):
            if (R9 / ("final_%s.json" % arm)).exists():
                out["arms"][arm] = _arm_block(arm)
    # ---- V1 ----
    v1 = {"ref": "M0 = round8 p2（r120，同 seed 配对）", "per_arm": {}}
    for arm in [a for a in ("M1", "M2", "M3", "M1_r3", "M2_r3") if a in out["arms"]]:
        b = out["arms"][arm]
        pr = _paired(b["_nb"], m0)
        br = _branch(pr, b["eligible_for_branch"])
        v1["per_arm"][arm] = {"paired": pr, **br,
                              "eligible_for_branch": b["eligible_for_branch"],
                              "note": None if b["eligible_for_branch"] else "标定未进带，仅描述"}
    hit = [a for a, v in v1["per_arm"].items() if v["branch"] == "A"]
    if not any(v["eligible_for_branch"] for v in v1["per_arm"].values()):
        v1["conclusion"] = {"branch": None, "text": "判据未建立：V1 无臂具判支资格"}
    elif hit:
        v1["conclusion"] = {"branch": "A", "text": "映射层可修", "arms": hit}
    elif any(v["branch"] == "B" for v in v1["per_arm"].values()):
        v1["conclusion"] = {"branch": "B", "text": "仍是权衡",
                            "arms": [a for a, v in v1["per_arm"].items() if v["branch"] == "B"]}
    else:
        v1["conclusion"] = {"branch": "C", "text": "反解算子不是瓶颈（限本轮被试范围）"}
    # ---- addendum_3 预声明三结局 ----
    new_arms = [a for a in ("M1_r3", "M2_r3") if a in v1["per_arm"]]
    if ADDENDUM3_SHA and new_arms:
        new_in = [a for a in new_arms if v1["per_arm"][a]["eligible_for_branch"]]
        if any(a in hit for a in new_arms):
            v1["conclusion"]["addendum3_outcome"] = \
                "结局一：重标定臂进带且满足 A → V1 改判 A"
        elif new_in:
            v1["conclusion"]["addendum3_outcome"] = \
                "结局二：重标定臂进带但未满足 A/B → V1 维持 C"
            v1["conclusion"]["scope_note"] = \
                "c* 侧已在匹配强度上验证；q90 尾部裁剪（M3）无效"
        else:
            v1["conclusion"]["addendum3_outcome"] = \
                "结局三：重标定臂仍不进带 → V1 维持 C"
            v1["conclusion"]["scope_note"] = \
                "c* 侧仍未验证，不得写「c* 不是瓶颈」"
    out["v1"] = v1
    # ---- V2 ----
    v2 = {"ref": "旧先验 round5b G1B_200（同 seed 配对）", "per_arm": {}}
    for arm in ("L", "M3B"):
        b = out["arms"][arm]
        pr = _paired(b["_nb"], old)
        br = _branch(pr, b["eligible_for_branch"])
        v2["per_arm"][arm] = {"paired": pr, **br,
                              "eligible_for_branch": b["eligible_for_branch"]}
    elig_v2 = [a for a, v in v2["per_arm"].items() if v["eligible_for_branch"]]
    hit2 = [a for a in elig_v2 if v2["per_arm"][a]["branch"] == "A"]
    if not elig_v2:
        v2["conclusion"] = {"branch": None, "text": "判据未建立：V2 无臂具判支资格"}
    elif hit2:
        v2["conclusion"] = {"branch": "A2", "text": "低注入段新先验更优", "arms": hit2}
    elif any(v2["per_arm"][a]["branch"] == "B" for a in elig_v2):
        v2["conclusion"] = {"branch": "B2", "text": "低注入段是权衡",
                            "arms": [a for a in elig_v2 if v2["per_arm"][a]["branch"] == "B"]}
    else:
        v2["conclusion"] = {"branch": "C2", "text": "低注入段新先验无可分辨优势"}
    out["v2"] = v2
    # ---- V2b（M3b 对 L）----
    pr = _paired(out["arms"]["M3B"]["_nb"], {s: {"body": v["body_dev_mm"], "dpk": v["dpk_N"],
                                                "att": v["att_deg"]}
                                            for s, v in out["arms"]["L"]["_nb"].items()})
    if pr["dpk_diff_mean"] <= -0.20 and pr["body_diff_mean"] <= 0.20:
        b2b = {"branch": "V2b-1", "text": "cap 有效且不牺牲 body"}
    elif pr["dpk_diff_mean"] <= -0.20:
        b2b = {"branch": "V2b-2", "text": "cap 降 δpk 但 body 有代价"}
    else:
        b2b = {"branch": "V2b-3", "text": "cap 未降 δpk"}
    out["v2b"] = {"ref": "L（同 seed 配对）", "paired": pr, **b2b,
                  "note": "M3b 的 cap=0.020 使 satB 构造性归零，该事实只作机制核对、不作改善证据"}
    # ---- 标定轨迹 ----
    out["calibration"] = {}
    for arm in [a for a in ("M1", "M2", "M3", "L", "M3B", "M1_r3", "M2_r3") if a in ARMS]:
        p = CAL_DIR / ARMS[arm]["summary"]
        if p.exists():
            cs = json.loads(p.read_text(encoding="utf-8"))
            out["calibration"][arm] = {"g_star": cs["g_star"], "in_band": cs["in_band"],
                                       "trace": [{"k": a["attempt"], "g": a["g"],
                                                  "median_ratio": a["median_ratio"],
                                                  "in_band": a["in_band"]}
                                                 for a in cs["attempts"]]}
    gL = out["calibration"].get("L", {}).get("g_star")
    gM3B = out["calibration"].get("M3B", {}).get("g_star")
    if gL and gM3B:
        out["v2b"]["g_star_compare"] = {
            "g_star_L": gL, "g_star_M3B": gM3B,
            "abs_diff": abs(gM3B - gL), "rel_diff": abs(gM3B - gL) / gL,
            "ratio_L": out["arms"]["L"]["ratio_median"],
            "ratio_M3B": out["arms"]["M3B"]["ratio_median"],
            "ratio_diff": out["arms"]["M3B"]["ratio_median"] - out["arms"]["L"]["ratio_median"],
            "note": "独立对分（增补 §5 不得共享）；两者是否收敛相同即「cap 不动中位」的实测检验"}
    # ---- 偏差 ----
    out["deviations"] = [
        {"id": "DV1", "what": "M1/M2 各 5 次标定均未进带：比例更新式 + ±2× 夹把 g 锁进 2-周期"
                              "（M1 0.0068↔0.0131、M2 0.025↔0.05），陡段未被探测",
         "impact": "按 §5.1 取最近点、eligible_for_branch=false，30 trials 只作描述；"
                   "建议 round10 对所有臂改用几何对分（第三次同因失败：round8 p1、今日 M1/M2）"},
        {"id": "DV2", "what": "M3b 改走独立几何对分（Chief 原话是继承 L 的 g*，Judger 按增补 §5 更正为各自独立）",
         "impact": "多 6 个标定 trial；换来 |g*_M3b − g*_L| 与 ratio 差的实测检验，见 v2b.g_star_compare"},
        {"id": "DV3", "what": "cap 常数口径：float32 累加范数得 3.9656655788421631，"
                              "float64 得 3.9656656674933703，差 8.87e-08",
         "impact": "按增补 §2-③ 冻结 float64 路径值；两者对判据无影响"},
        {"id": "DV4", "what": "cap_hit 审计口径：预注册 §3.2 原写逐 trial 9–12%，实测逐 seed "
                              "9.72%/8.61%/8.89% 有两个越下界",
         "impact": "按 addendum_2 改为臂级 30 trials 中位 ∈[0.05,0.15]，逐 trial 只报 min/median/max"},
        {"id": "DV5", "what": "[policy ready] 在预注册 §3.3 的字段后多一个 cap_domain=raw|inj|none",
         "impact": "M3b 的 0.020 在注入域，无域名会有歧义；解析按 token 名取值不受影响"},
    ]
    # ---- 预期核对 ----
    a3 = out["arms"]["M3"]
    a1 = out["arms"]["M1"]
    a2 = out["arms"]["M2"]
    aL = out["arms"]["L"]
    aB = out["arms"]["M3B"]
    out["expectations"] = {
        "E1": {"predicted": "M1/M2 的 δpk 低于 M0（正则更强），but body 可能变差",
               "observed": {"M1": {"ratio": a1["ratio_median"], "dpk_mean": a1["dpk_mean"],
                                   "body_mean": a1["body_mean"],
                                   "note": "比值 2.11 远超目标（失配 +90.7%），作废口径"},
                            "M2": {"ratio": a2["ratio_median"], "dpk_mean": a2["dpk_mean"],
                                   "body_mean": a2["body_mean"],
                                   "note": "比值 3.46（+212.7%），四门大面积破，作废口径"}},
               "verdict": "不成立且不可用于判据：两臂标定均未进带，读数对应的是更强注入而非同强度"},
        "E2": {"predicted": "M3 的 δpk 峰值明显下降而 body 中位变化较小",
               "observed": {"dpk_diff_vs_M0": out["v1"]["per_arm"]["M3"]["paired"]["dpk_diff_mean"],
                            "body_diff_vs_M0": out["v1"]["per_arm"]["M3"]["paired"]["body_diff_mean"],
                            "satB_median": a3["satB_median"], "satB_M0": None},
               "verdict": "见 v1.per_arm.M3（按 A/B/C 判，本字段只登记）"},
        "E3": {"predicted": "V2 的 L 臂 body 差可能仍 <0.20 mm（预期 C2 概率大）",
               "observed": {"L_body_diff_vs_old": out["v2"]["per_arm"]["L"]["paired"]["body_diff_mean"],
                            "L_dpk_diff_vs_old": out["v2"]["per_arm"]["L"]["paired"]["dpk_diff_mean"]},
               "verdict": "见 v2"},
        "E4": {"predicted": "ratio(g) 跳变若随 cap/算子移动，支持跳变来自 clip/反解层",
               "observed": {"cstar_1e-3": "L 对分把同一点测成连续陡坡：g=0.004→0.2197、0.005→0.4506、"
                                          "0.00559017→0.7743、0.00625→1.107",
                            "cstar_1e-2": "跳变区间上移至 0.00677(0.2494)→0.0125(2.1110)，×8.5",
                            "cstar_1e-1": "跳变区间上移至 0.025(0.2725)→0.05(3.4614)，×12.7"},
               "verdict": "登记为事实：跳变位置随 c* 上移、幅度随 c* 放大，与「跳变在映射/clip 侧」相容；"
                          "不作因果结论"},
        "P1": {"predicted": "M3（q90 裁剪）近零效果",
               "observed": {"body_diff": out["v1"]["per_arm"]["M3"]["paired"]["body_diff_mean"],
                            "dpk_diff": out["v1"]["per_arm"]["M3"]["paired"]["dpk_diff_mean"],
                            "branch": out["v1"]["per_arm"]["M3"]["branch"]}},
        "P2": {"predicted": "M3b δpk 显著降、satB→0、body 可能略升",
               "observed": {"dpk_diff_vs_old": out["v2"]["per_arm"]["M3B"]["paired"]["dpk_diff_mean"],
                            "body_diff_vs_old": out["v2"]["per_arm"]["M3B"]["paired"]["body_diff_mean"],
                            "satB_median": aB["satB_median"], "satB_L": aL["satB_median"],
                            "cap_hit": aB.get("cap_hit")}},
        "P2b": {"predicted": "V2b 落 V2b-1 或 V2b-2",
                "observed": {"branch": out["v2b"]["branch"],
                             "dpk_diff_vs_L": out["v2b"]["paired"]["dpk_diff_mean"],
                             "body_diff_vs_L": out["v2b"]["paired"]["body_diff_mean"]}},
        "P3": {"predicted": "M1/M2 的 g 在 0.02/0.045 量级",
               "observed": {"M1_g_star": out["arms"]["M1"]["g_star"],
                            "M2_g_star": out["arms"]["M2"]["g_star"]}},
    }
    for arm in out["arms"].values():
        arm.pop("_nb", None)
    out["wall_clock"] = {"chain1_calibration_s": 657, "chain2_trials_s": 2632,
                         "preflight_s": 49, "anchors_s": 38, "budget_s": 7200,
                         "note": "chain1 13:29:44→13:40:41（45 标定 trials）；"
                                 "chain2 13:40:55→14:24:47（M3B 6 标定 + 150 trials）"}
    p = R9 / "result_round9.json"
    p.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[V1] %s" % json.dumps(out["v1"]["conclusion"], ensure_ascii=False))
    print("[V2] %s" % json.dumps(out["v2"]["conclusion"], ensure_ascii=False))
    print("[V2b] %s" % json.dumps(out["v2b"]["branch"], ensure_ascii=False))
    for arm, b in out["arms"].items():
        print("[ARM %-3s] ratio=%.6f mism=%+.4f elig=%s body=%.6f dpk=%.6f satB=%s cap_hit=%s"
              % (arm, b["ratio_median"], b["mismatch"], b["eligible_for_branch"],
                 b["body_mean"], b["dpk_mean"], b["satB_median"],
                 None if not b.get("cap_hit") else round(b["cap_hit"]["median"], 4)))
    print("[OUT] %s %d B %s" % (p.name, p.stat().st_size, _sha(p)))
    return 0


def main() -> int:
    a = sys.argv[1:]
    if not a:
        print(__doc__)
        return 2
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
    print("unknown phase", a)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
