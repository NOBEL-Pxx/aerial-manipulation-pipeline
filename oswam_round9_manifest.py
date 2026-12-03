# -*- coding: utf-8 -*-
"""Build results/oswam_round9/data_sha_round9.json（150 trials + anchors + 标定 + pins）。"""
import importlib.util
import json
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parent


def sha(p):
    import hashlib
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def load(name, fn):
    spec = importlib.util.spec_from_file_location(name, str(BASE / fn))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main():
    run = load("r9run", "oswam_round9_run.py")
    m = run.m
    R9 = m.R9
    files, trials, bad = {}, [], []

    def add(p: Path):
        p = Path(p)
        if p.exists():
            files[str(p.relative_to(BASE)).replace("\\", "/")] = {
                "bytes": p.stat().st_size, "sha256": sha(p)}

    arm_names = [a for a in run.ARMS if (R9 / ("final_%s.json" % a)).exists()]
    for arm in arm_names:
        cal = json.loads((R9 / "calibration" / run.ARMS[arm]["summary"]).read_text(encoding="utf-8"))
        k = dict(g=cal["g_star"], c_star=cal["c_star"], tail_q=cal["tail_q"],
                 cap=cal["cap"], cap_inj=cal["cap_inj"])
        for s in m.SEEDS:
            d = R9 / "closed_loop" / run.ARMS[arm]["dir"] / ("seed_%d" % s)
            for nm in ("data.npz", "diag.npz", "summary.json", "command.json"):
                add(d / nm)
            chk = run._check_trial(d, k)
            chk["arm"], chk["seed"] = arm, s
            trials.append(chk)
            if not chk["ok"]:
                bad.append(chk)
    for f in sorted((R9 / "anchors").rglob("*")):
        if f.is_file():
            add(f)
    for f in sorted((R9 / "calibration").rglob("*")):
        if f.is_file() and f.suffix in (".json",) or (f.is_file() and f.name == "diag.npz"):
            add(f)
    for arm in ("M1", "M2", "M3", "L", "M3B"):
        add(R9 / ("final_%s.json" % arm))
    for nm in ("result_round9.json", "report.log", "PREREG_round9.md",
               "PREREG_round9_addendum_1.md", "PREREG_round9_addendum_2.md",
               "config/tail_cap.json", "preflight/check.json"):
        add(R9 / nm)

    def pin(p):
        p = Path(p)
        return {"path": str(p.relative_to(BASE)).replace("\\", "/"),
                "sha256": sha(p) if p.exists() else None,
                "exists": p.exists(), "bytes": p.stat().st_size if p.exists() else None}

    res = json.loads((R9 / "result_round9.json").read_text(encoding="utf-8"))
    out = {
        "what": "round9 映射层修复的数组清单与冻结件 pins（PREREG_round9 + addendum_1/2）",
        "seeds": list(m.SEEDS),
        "arm": run.ARM,
        "arms": {a: {"g_star": res["arms"][a]["g_star"],
                     "c_star": res["arms"][a]["c_star"],
                     "tail_q": res["arms"][a]["tail_q"],
                     "cap": res["arms"][a]["cap"],
                     "cap_inj": res["arms"][a]["cap_inj"],
                     "ratio_median": res["arms"][a]["ratio_median"],
                     "mismatch": res["arms"][a]["mismatch"],
                     "eligible_for_branch": res["arms"][a]["eligible_for_branch"]}
                 for a in res["arms"]},
        "counts": {
            "trials_per_arm": 30, "arms": len(arm_names),
            "expected_trials": 30 * len(arm_names),
            "data_npz": sum(1 for k in files if k.endswith("/data.npz")),
            "summary_json": sum(1 for k in files if k.endswith("/summary.json")),
            "threeway_checked": len(trials), "threeway_ok": len(trials) - len(bad),
            "note": "data_npz/summary 计数含 anchors 与标定 trial；threeway 覆盖全部正式 trial"
                    "（五臂 150 + addendum_3 重标定两臂 60）",
        },
        "prereg": {k: pin(R9 / k) for k in run.PREREG},
        "pins": {
            "prereg": pin(R9 / "PREREG_round9.md"),
            "addendum_1": pin(R9 / "PREREG_round9_addendum_1.md"),
            "addendum_2": pin(R9 / "PREREG_round9_addendum_2.md"),
            "weights": pin(m.W_FILE),
            "runner": pin(BASE / "oswam_round9_closedloop.py"),
            "driver": pin(BASE / "oswam_round9_run.py"),
            "manifest_builder": pin(BASE / "oswam_round9_manifest.py"),
            "tail_cap": pin(R9 / "config" / "tail_cap.json"),
            "source_teleop": pin(R9 / "source" / "teleop_m1.py"),
            "source_tasks": pin(R9 / "source" / "w7_2p4c_tasks.py"),
            "anchors_json": pin(R9 / "anchors" / "anchors.json"),
            "result": pin(R9 / "result_round9.json"),
            "m0_reused": pin(BASE / "results/oswam_round8/result_round8.json"),
            "old_prior_reused": pin(BASE / "results/oswam_round5b/result_round5b.json"),
        },
        "threeway": {
            "rule": "console(c*/weights/g/tail_q/cap/cap_domain) ↔ command.json(g/c_star/tail_q/cap/cap_inj) "
                    "↔ diag(gain/c_star)；容差 1e-15；M3b 另核逐帧 ‖du_injected[0:5]‖ ≤ 0.020+1e-8",
            "checked": len(trials), "ok": len(trials) - len(bad), "bad": bad[:5],
            "all_ok": not bad,
        },
        "cap_audit": {a: res["arms"][a].get("cap_hit") for a in res["arms"] if res["arms"][a].get("cap_hit")},
        "files": files,
        "missing": [],
        "write_scope": "本块只写 results/oswam_round9/** 与项目根 oswam_round9_*.py；round1–round8 只读",
        "wall_clock": {
            "preflight_s": 49, "anchors_s": 38, "calibration_chain_s": 657,
            "trials_chain_s": 2632, "total_measured_s": 49 + 38 + 657 + 16 + 2632,
            "budget_s": 7200,
            "note": "preflight 13:27:58 起；标定链 13:29:44→13:40:41（45 trials）；"
                    "采集链 13:40:55→14:24:47（M3B 6 标定 + 150 trials）",
        },
    }
    miss = [v["path"] for v in out["pins"].values() if not v["exists"]]
    out["missing"] = miss
    p = R9 / "data_sha_round9.json"
    p.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[COUNTS] %s" % json.dumps(out["counts"], ensure_ascii=False))
    print("[THREEWAY] %d checked / %d ok / %d bad" % (len(trials), len(trials) - len(bad), len(bad)))
    print("[CAP_AUDIT] %s" % json.dumps({k: (None if v is None else {
        "median": round(v["median"], 4), "in_band": v.get("in_audit_band")}) for k, v in out["cap_audit"].items()},
        ensure_ascii=False))
    print("[MISSING] %s" % miss)
    print("[OUT] %s %d B %s" % (p.name, p.stat().st_size, sha(p)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
