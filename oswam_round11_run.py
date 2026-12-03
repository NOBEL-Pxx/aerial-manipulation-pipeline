# -*- coding: utf-8 -*-
"""OSWAM round11 驱动（PREREG_round11 + addendum_1 v1.1 + v1.2 口径）。

用法：
  python -X utf8 oswam_round11_run.py mass   # A3：从仿真读定 m_total（非判定数据）
  python -X utf8 oswam_round11_run.py gate   # R1.2 量纲核对（A1 差分判据，2 trials，只记录）
"""
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("r11", str(BASE / "oswam_round11_closedloop.py"))
m = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(m)

R11 = m.R11
R10 = m.R10
ARM = "R7_H128_S0"
C_STAR = 1e-3
LEVEL = 1.25
GUST = 60
DT = 1.0 / 60.0
RHO, CD = 1.225, 1.0
M_MIN = 1.355
PH0 = R11 / "phase0"
# Judger v1.2：两个 seed 的 round10 A0 逐字节靶（完整 64 位，不经转述）
DATA_TARGET = {
    5101: "b1b5fa8e12c369f1f5c22c6b736f5309161d224267c43750fa320b1e24d490d8",
    5102: "adcb8e1644348cca5674034502fd87beff9bd3ebe0673383aab7471cc77c7e39",
}


def _sha(p):
    import hashlib
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def _run(arm, seed, d, g=None, log_ap=False, ff=False, kff=1.0, sx=1.0, sy=1.0,
         mtotal=None, task="wind"):
    if (d / "summary.json").exists():
        return
    m._run_trial("A0" if arm == "A0" else ARM, seed, d, C_STAR, m._ctx_nominal(),
                 g=g, task=task, level=(LEVEL if task == "wind" else None),
                 gust_frames=(GUST if task == "wind" else None),
                 r11_log_ap=log_ap, r11_ff=ff, r11_kff=kff, r11_sx=sx, r11_sy=sy,
                 r11_mtotal=mtotal)


def phase_mass():
    PH0.mkdir(parents=True, exist_ok=True)
    d = PH0 / "mass_probe" / "seed_5101"
    _run("A0", 5101, d, g=None, task="track")
    s = json.loads((d / "summary.json").read_text(encoding="utf-8"))
    mt = s.get("m_total")
    doc = {"what": "A3 m_total 读定（base + 各 link 质量之和，取自仿真 robot.data.body_mass）",
           "m_total": mt, "probe_dir": str(d.relative_to(BASE)).replace("\\", "/"),
           "probe_task": "track（无阵风、非判定数据）",
           "probe_data_sha256": _sha(d / "data.npz"),
           "probe_summary_sha256": _sha(d / "summary.json"),
           "rule": "sum(robot.data.body_mass)；由任务模块写 summary，driver 只读",
           "m_min": M_MIN, "ok": bool(mt is not None and float(mt) >= M_MIN),
           "ts": time.strftime("%Y-%m-%dT%H:%M:%S")}
    (R11 / "run_phase0.json").write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n",
                                        encoding="utf-8")
    print(json.dumps(doc, ensure_ascii=False))
    return 0 if doc["ok"] else 8


def _load_ap(d: Path):
    """读 ff_frames.jsonl；缺失返回 None（v1.2：闸须输出“证据缺失 STOP”，不得崩溃）。"""
    if not (d / "summary.json").exists():
        return None
    if not (d / "ff_frames.jsonl").exists():
        return None
    s = json.loads((d / "summary.json").read_text(encoding="utf-8"))
    rows = [json.loads(l) for l in (d / "ff_frames.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]
    ax = np.asarray([r["ap_x"] for r in rows], dtype=float)
    ay = np.asarray([r["ap_y"] for r in rows], dtype=float)
    return {"summary": s, "ax": ax, "ay": ay, "n": np.sqrt(ax ** 2 + ay ** 2),
            "lines": len(rows), "ap_x_nonnull": int(np.isfinite(ax).sum())}


def _audit(d: Path):
    """du_injected absmax / gain / du_raw absmax / cap_hit（证明“只记录、不施加”）。"""
    out = {"du_injected_absmax": None, "gain": None, "du_raw_absmax": None, "cap_hit_sum": None}
    p = d / "diag.npz"
    if not p.exists():
        return out
    z = np.load(p)
    if "du_injected" in z.files:
        out["du_injected_absmax"] = float(np.abs(z["du_injected"]).max())
    if "du_raw" in z.files:
        out["du_raw_absmax"] = float(np.abs(z["du_raw"]).max())
    if "gain" in z.files:
        out["gain"] = float(z["gain"])
    if "cap_hit" in z.files:
        out["cap_hit_sum"] = float(np.asarray(z["cap_hit"]).sum())
    return out


def phase_gate():
    p0 = R11 / "run_phase0.json"
    if not p0.exists():
        print("[GATE] 缺 run_phase0.json（先跑 mass），拒绝开跑")
        return 9
    mt = json.loads(p0.read_text(encoding="utf-8"))["m_total"]
    if mt is None or float(mt) < M_MIN:
        print("[GATE] m_total=%s < %.3f，按 R4 上报、不跑" % (mt, M_MIN))
        return 8
    mt = float(mt)
    PH0.mkdir(parents=True, exist_ok=True)
    out, missing = {}, []
    for s in (5101, 5102):
        d = PH0 / "r12_gate" / ("seed_%d" % s)
        _run(ARM, s, d, g=0.0, log_ap=True, ff=False, mtotal=mt)
        au = _audit(d)
        ap = _load_ap(d)
        tgt = DATA_TARGET[s]
        got = _sha(d / "data.npz") if (d / "data.npz").exists() else None
        rec = {"m_total": mt, **au, "data_sha256": got, "data_sha256_target": tgt,
               "data_bit_equal": bool(got == tgt)}
        if ap is None:
            missing.append(s)
            rec.update({"error": "ff_frames missing（证据缺失 → 停在 Phase 0）",
                        "ff_frames_lines": 0, "ap_x_nonnull": 0,
                        "median_ax_114_119": None, "median_ax_121_126": None,
                        "delta_ax": None, "ratio": None, "pass": False})
            out[str(s)] = rec
            print(json.dumps({"seed": s, **rec}, ensure_ascii=False), flush=True)
            continue
        A = float(ap["summary"].get("A_m2"))
        Fw = 0.5 * RHO * CD * A * LEVEL ** 2
        f_over_m = Fw / mt
        m1 = float(np.median(ap["ax"][121:127]))
        m0 = float(np.median(ap["ax"][114:120]))
        dax = m1 - m0
        ratio = dax / f_over_m
        both_ok = (rec["data_bit_equal"] and au["du_injected_absmax"] == 0.0
                   and au["gain"] == 0.0 and ap["lines"] == 360
                   and ap["ap_x_nonnull"] == 360)
        rec.update({"A_m2": A, "F_wind_N": Fw, "F_over_m": f_over_m,
                    "median_ax_114_119": m0, "median_ax_121_126": m1,
                    "delta_ax": dax, "ratio_delta_over_Fm": ratio,
                    "ff_frames_lines": ap["lines"], "ap_x_nonnull": ap["ap_x_nonnull"],
                    "record_norm_pre": float(np.median(ap["n"][60:120])),
                    "record_norm_gust": float(np.median(ap["n"][120:180])),
                    "record_ay_gust": float(np.median(ap["ay"][120:180])),
                    "audit_ok": bool(both_ok),
                    "pass": bool(both_ok and dax > 0 and 0.5 <= ratio <= 2.0)})
        out[str(s)] = rec
        print(json.dumps({"seed": s, **rec}, ensure_ascii=False), flush=True)
    if missing:
        verdict, rc = "证据缺失 STOP（ff_frames 未落盘，闸不可复核）", 10
    else:
        ok = all(v.get("pass") for v in out.values())
        verdict, rc = ("PASS" if ok else "STOP"), (0 if ok else 7)
    doc = {"gate": "R1.2（v1.1 A1 差分判据 + v1.2 审计字段）", "level": LEVEL,
           "m_total": mt, "m_total_source": "results/oswam_round11/run_phase0.json",
           "data_targets": {str(k): v for k, v in DATA_TARGET.items()},
           "criterion": "Δâ_x = med(ax[121..126]) − med(ax[114..119])；"
                        "要求 Δâ_x>0 且 Δâ_x/(F_wind/m_total) ∈ [0.5,2.0]；"
                        "另要求 du_injected_absmax=0、gain=0、data.npz 与 round10 A0 同 seed 逐字节、"
                        "ff_frames 360 行且 ap_x 全非空；两 seed 都必须过",
           "per_seed": out, "missing_ff_frames": missing, "all_pass": bool(rc == 0),
           "verdict": verdict, "ts": time.strftime("%Y-%m-%dT%H:%M:%S")}
    (PH0 / "r12_gate.json").write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n",
                                       encoding="utf-8")
    print("[GATE R1.2] %s" % verdict)
    return rc


def main():
    a = sys.argv[1:]
    if not a:
        print(__doc__)
        return 2
    if a[0] == "mass":
        return phase_mass()
    if a[0] == "gate":
        return phase_gate()
    print("unknown phase", a)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
