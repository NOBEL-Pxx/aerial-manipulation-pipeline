# -*- coding: utf-8 -*-
"""OSWAM round10 驱动（PREREG_round10：1 s 阵风 + IAE）。

用法：
  python -X utf8 oswam_round10_run.py anchor
  python -X utf8 oswam_round10_run.py tier
  python -X utf8 oswam_round10_run.py calibrate P075|P110
  python -X utf8 oswam_round10_run.py final A0|P075|P110
  python -X utf8 oswam_round10_run.py report
"""
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("r10", str(BASE / "oswam_round10_closedloop.py"))
m = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(m)

R10 = m.R10
R9 = m.R9
ARM = "R7_H128_S0"
ANC_DIR = R10 / "anchors"
CAL_DIR = R10 / "calibration"
CFG = R10 / "config" / "tier.json"
C_STAR = 1e-3
GUST_FRAMES = 60
ONSET = 120
DT = 1.0 / 60.0
TARGETS = {"P075": 0.7553077014, "P110": 1.1069367125}
TIERS = (1.0, 1.25, 1.5, 2.0)          # addendum_2 §3：四档（删 T4=5.0 条款）
MAX_ATT, G_MIN, G_MAX = 5, 1.0 / 4000, 1.0 / 2
ANCHOR_SHA = "2E39C4F823A841FDC78A6C27DA378E3D039F68511440060BFBE679FA03283645"
PREREG = {"PREREG_round10.md":
          "5444350a88faff701721ea1f4c894b6b3c2762c5a7d9c6b057b343616ad8c4e0",
          "PREREG_round10_addendum_1.md":
          "ded52345a76efd8ec15aa90f0cc0af9f15ec645092daf897f85ccd94173707e6",
          "PREREG_round10_addendum_2.md":
          "9a13a41717129510d503e0acfb24b0c248bb6a8c3d131e304ed1b7025dd9d60e"}


def _sha(p):
    import hashlib
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def _e_t(d: Path):
    z = np.load(d / "data.npz")
    a = z["data"] if "data" in z.files else z[list(z.files)[0]]
    s = json.loads((d / "summary.json").read_text(encoding="utf-8"))
    p0 = s.get("p0_w")
    if p0 is None:
        return None, None, None
    p = a[:, 13:16]
    e = 1000.0 * np.linalg.norm(p - np.asarray(p0, dtype=float).reshape(1, 3), axis=1)
    return e, s, a


def _metrics(d: Path) -> dict:
    e, s, a = _e_t(d)
    if e is None:
        return {"valid": False, "reason": "p0_w missing"}
    seg = 0.5 * (e[120:359] + e[121:360]) * DT
    iae = float(seg.sum())
    b = 2.0 * float(e[60:120].max())
    t_star, censored = None, True
    for t in range(120, 360):
        if float(e[t:min(t + 60, 360)].max()) <= b:
            t_star, censored = t, False
            break
    rec = 3.98333 if censored else (t_star - 120) / 60.0
    return {"valid": True, "iae": iae, "iae_post": float((0.5 * (e[180:359] + e[181:360]) * DT).sum()),
            "peak": float(e[120:360].max()), "band_b": b, "recovery_s": rec,
            "censored": censored, "p0_w": s.get("p0_w"), "A_m2": s.get("A_m2"),
            "wind_mps": s.get("wind_mps"), "gust_frames": s.get("gust_frames"),
            "pass_": bool(s.get("pass_")), "abort": s.get("abort"),
            "body": s.get("body_pos_dev_mm"), "att": s.get("attitude_dev_deg"),
            "dpk": s.get("dpk_N"), "rms_post": s.get("joint_rms_post_rad"),
            "crash": bool(s.get("crash", False))}


def _run(arm, seed, d, g=None, level=None, task="wind", gust=GUST_FRAMES):
    if (d / "summary.json").exists():
        return
    m._run_trial("A0" if arm == "A0" else ARM, seed, d, C_STAR, m._ctx_nominal(),
                 g=g, task=task, level=level, gust_frames=(gust if task == "wind" else None))


def phase_anchor():
    ANC_DIR.mkdir(parents=True, exist_ok=True)
    d = ANC_DIR / "A0_5101"
    _run("A0", 5101, d, g=None, task="track", gust=None)
    got = _sha(d / "data.npz").upper()
    (ANC_DIR / "anchors.json").write_text(json.dumps(
        {"anchor": "A0_5101", "sha256": got, "expected": ANCHOR_SHA,
         "bytes": (d / "data.npz").stat().st_size,
         "bit_equal": got == ANCHOR_SHA}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[ANCHOR] %s %s" % ("PASS" if got == ANCHOR_SHA else "ABORT", got))
    return 0 if got == ANCHOR_SHA else 3


def phase_tier():
    rows = {}
    for v in TIERS:
        # addendum_1 §6.0：重跑走 *_rerun 目录，与 pre-addendum 物理隔离
        tdir = CAL_DIR / ("tier_%.1f_rerun" % v)
        tdir.mkdir(parents=True, exist_ok=True)
        rec = []
        for s in range(5101, 5107):
            d = tdir / ("seed_%d" % s)
            _run("A0", s, d, g=None, level=v)
            mm = _metrics(d)
            rec.append(mm)
            print(json.dumps({"tier": v, "seed": s, "peak": None if not mm["valid"] else round(mm["peak"], 3),
                              "iae": None if not mm["valid"] else round(mm["iae"], 3),
                              "pass": mm.get("pass_")}, ensure_ascii=False), flush=True)
        pk = float(np.median([r["peak"] for r in rec if r["valid"]])) if any(r["valid"] for r in rec) else None
        sT = sum(1 for r in rec if r["valid"] and r["pass_"])
        rows[str(v)] = {"v_wind": v, "pk_median": pk, "s_T": sT, "n": len(rec),
                        "in_band": bool(pk is not None and 5.0 <= pk <= 10.0 and sT in (3, 4, 5)),
                        "rows": rec}
        print("[TIER %.1f] pk_median=%.3f s_T=%d/%d in_band=%s"
              % (v, -1 if pk is None else pk, sT, len(rec), rows[str(v)]["in_band"]), flush=True)
    # 只报数，不选档（addendum_2 §3：由 Judger 复算后拍板）
    rep = {"tiers": {k: {kk: vv for kk, vv in r.items() if kk != "rows"} for k, r in rows.items()},
           "detail": rows, "budget": len(rows) * 6}
    (CAL_DIR / "tiers_report.json").write_text(
        json.dumps(rep, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[TIER REPORT] -> calibration/tiers_report.json（未选档，等 Judger 拍板）")
    return 0


def phase_pick():
    """按 PREREG §3.4 规则（addendum_2：四档、删 T4 条款）选档并落 config/tier.json。"""
    rep = json.loads((CAL_DIR / "tiers_report.json").read_text(encoding="utf-8"))
    rows = rep["tiers"]
    inb = [k for k, r in rows.items() if r["in_band"]]
    all_easy = all(r["pk_median"] is not None and r["pk_median"] < 5.0 and r["s_T"] >= 5
                   for r in rows.values())
    if inb:
        pick = min(inb, key=lambda k: (abs(rows[k]["s_T"] - 4), rows[k]["v_wind"]))
        rule, tier_in_band = "rule1(in_band)", True
    elif all_easy:
        pick = min(rows, key=lambda k: rows[k]["v_wind"])
        rule, tier_in_band = "rule2(all_easy,停机记设计失败)", False
    else:
        cand = {k: r for k, r in rows.items() if r["pk_median"] is not None}
        D = {k: abs(r["pk_median"] - 7.5) / 2.5 + abs(r["s_T"] / 6.0 - 2.0 / 3.0) / (1.0 / 3.0)
             for k, r in cand.items()}
        pick = min(D, key=lambda k: (D[k], cand[k]["v_wind"]))
        rule, tier_in_band = "rule3(minD)", False
    doc = {"rule": rule, "picked": pick, "v_wind": rows[pick]["v_wind"],
           "tier_in_band": tier_in_band,
           "tiers": {k: {kk: vv for kk, vv in r.items()} for k, r in rows.items()}}
    CFG.parent.mkdir(parents=True, exist_ok=True)
    CFG.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[TIER PICK] %s v=%s tier_in_band=%s" % (rule, doc["v_wind"], tier_in_band))
    return 0


def _tier_v():
    return float(json.loads(CFG.read_text(encoding="utf-8"))["v_wind"])


def _cal_attempt(arm, k, g):
    v = _tier_v()
    lo, hi = TARGETS[arm] * 0.85, TARGETS[arm] * 1.15
    rs = []
    for s in (5101, 5102, 5103):
        d = CAL_DIR / ("%s_%d" % (arm, k)) / ("seed_%d" % s)
        _run(arm, s, d, g=g, level=v)
        rs.append(m._inject_ratio(d) if (d / "diag.npz").exists() else float("nan"))
        print("[CAL %s #%d] g=%.8f seed=%d ratio=%.6f" % (arm, k, g, s, rs[-1]), flush=True)
    med = float(np.nanmedian(rs))
    doc = {"arm": arm, "attempt": k, "g": g, "target": TARGETS[arm], "band": [lo, hi],
           "ratios": [None if x != x else x for x in rs], "median_ratio": med,
           "in_band": bool(lo <= med <= hi), "tier_v": v,
           "ts": time.strftime("%Y-%m-%dT%H:%M:%S")}
    (CAL_DIR / ("%s_attempt_%d.json" % (arm, k))).write_text(
        json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[CAL %s #%d] median=%.6f in_band=%s" % (arm, k, med, doc["in_band"]), flush=True)
    return doc


def phase_calibrate(arm):
    CAL_DIR.mkdir(parents=True, exist_ok=True)
    hist = []
    g = 0.005590169943749474 if arm == "P075" else 0.00625
    lo_g, hi_g = (0.004, 0.00625) if arm == "P075" else (0.004, 0.00625)
    for k in range(1, MAX_ATT + 1):
        doc = _cal_attempt(arm, k, g)
        hist.append(doc)
        if doc["in_band"]:
            break
        if doc["median_ratio"] < TARGETS[arm]:
            lo_g = g
        else:
            hi_g = g
        g = float(np.sqrt(lo_g * hi_g))
    inb = [d for d in hist if d["in_band"]]
    gstar = inb[0]["g"] if inb else min(
        hist, key=lambda d: abs(np.log(max(d["median_ratio"], 1e-12) / TARGETS[arm])))["g"]
    doc = {"arm": arm, "g_star": gstar, "in_band": bool(inb), "target": TARGETS[arm],
           "attempts": hist, "tier_v": _tier_v()}
    (CAL_DIR / ("%s_summary.json" % arm)).write_text(
        json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[CAL %s] g*=%.10f in_band=%s" % (arm, gstar, bool(inb)))
    return 0


def phase_final(arm):
    v = _tier_v()
    g = None
    if arm != "A0":
        g = json.loads((CAL_DIR / ("%s_summary.json" % arm)).read_text(encoding="utf-8"))["g_star"]
    rows = []
    t0 = time.perf_counter()
    for s in m.SEEDS:
        d = R10 / "closed_loop" / arm / ("seed_%d" % s)
        _run(arm, s, d, g=g, level=v)
        mm = _metrics(d)
        rows.append({"seed": s, **mm})
        print(json.dumps({"arm": arm, "seed": s,
                          "iae": None if not mm["valid"] else round(mm["iae"], 3),
                          "peak": None if not mm["valid"] else round(mm["peak"], 3),
                          "rec": None if not mm["valid"] else round(mm["recovery_s"], 3),
                          "pass": mm.get("pass_")}, ensure_ascii=False), flush=True)
    doc = {"arm": arm, "g": g, "tier_v": v, "gust_frames": GUST_FRAMES, "onset_t": ONSET,
           "rows": rows, "wall_s": time.perf_counter() - t0,
           "weights_sha256": _sha(m.W_FILE)}
    (R10 / ("final_%s.json" % arm)).write_text(
        json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[FINAL %s] %d trials, wall %.1f min" % (arm, len(rows), doc["wall_s"] / 60))
    return 0


def main():
    a = sys.argv[1:]
    if not a:
        print(__doc__)
        return 2
    if a[0] == "anchor":
        return phase_anchor()
    if a[0] == "tier":
        return phase_tier()
    if a[0] == "pick":
        return phase_pick()
    if a[0] == "calibrate" and len(a) > 1:
        return phase_calibrate(a[1])
    if a[0] == "final" and len(a) > 1:
        return phase_final(a[1])
    print("unknown phase", a)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
