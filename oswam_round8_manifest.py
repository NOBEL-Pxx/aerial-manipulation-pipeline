# -*- coding: utf-8 -*-
"""Build results/oswam_round8/data_sha_round8.json.

Manifest = 60 trial 数组清单（data/diag/summary/command）+ anchor + 标定记录
+ 冻结件 pins + 三处一致审计 + 墙钟。只读 round1-round7，只写 round8。
"""
import importlib.util
import json
import sys
from datetime import datetime
from pathlib import Path

BASE = Path(__file__).resolve().parent


def sha(p: Path) -> str:
    import hashlib
    return hashlib.sha256(p.read_bytes()).hexdigest()


def load(name: str, fn: str):
    spec = importlib.util.spec_from_file_location(name, str(BASE / fn))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main() -> int:
    run = load("r8run", "oswam_round8_run.py")
    m = run.m
    R8 = run.R8

    def pin(p: Path) -> dict:
        p = Path(p)
        return {"path": str(p.relative_to(BASE)).replace("\\", "/") if p.is_absolute()
                else str(p).replace("\\", "/"),
                "sha256": sha(p) if p.exists() else None,
                "exists": p.exists(),
                "bytes": p.stat().st_size if p.exists() else None}

    # ---- per-trial hashes + three-way consistency -------------------------
    files, trials, bad = {}, [], []
    for pt, cfg in run.POINTS.items():
        tag = cfg["tag"]
        g_star = json.loads((R8 / "calibration" / ("%s_summary.json" % pt))
                            .read_text(encoding="utf-8"))["g_star"]
        root = R8 / "closed_loop" / run.ARM / tag
        for s in m.SEEDS:
            d = root / ("seed_%d" % s)
            for nm in ("data.npz", "diag.npz", "summary.json", "command.json"):
                f = d / nm
                if f.exists():
                    files[str(f.relative_to(BASE)).replace("\\", "/")] = {
                        "bytes": f.stat().st_size, "sha256": sha(f)}
            chk = run._check_trial(d, g_star)
            chk["point"], chk["seed"] = pt, s
            trials.append(chk)
            if not chk["ok"]:
                bad.append(chk)

    # ---- anchors / calibration / logs -------------------------------------
    anc = R8 / "anchors"
    for f in sorted(anc.rglob("*")):
        if f.is_file():
            files[str(f.relative_to(BASE)).replace("\\", "/")] = {
                "bytes": f.stat().st_size, "sha256": sha(f)}
    for f in sorted((R8 / "calibration").glob("*.json")):
        files[str(f.relative_to(BASE)).replace("\\", "/")] = {
            "bytes": f.stat().st_size, "sha256": sha(f)}
    for nm in ("final_r075.json", "final_r120.json", "result_round8.json",
               "final_p1.log", "final_p2.log", "report.log",
               "PREREG_round8.md", "PREREG_round8_addendum_1.md"):
        f = R8 / nm
        if f.exists():
            files[str(f.relative_to(BASE)).replace("\\", "/")] = {
                "bytes": f.stat().st_size, "sha256": sha(f)}
    pf = R8 / "preflight" / "check.json"
    if pf.exists():
        files[str(pf.relative_to(BASE)).replace("\\", "/")] = {
            "bytes": pf.stat().st_size, "sha256": sha(pf)}

    # ---- counts -----------------------------------------------------------
    counts = {
        "expected_trials": 2 * len(m.SEEDS),
        "data_npz": sum(1 for k in files if k.endswith("/data.npz")),
        "diag_npz": sum(1 for k in files if k.endswith("/diag.npz")),
        "summary_json": sum(1 for k in files if k.endswith("/summary.json")),
        "command_json": sum(1 for k in files if k.endswith("/command.json")),
        "anchor_dirs": len([p for p in anc.iterdir() if p.is_dir()]) if anc.exists() else 0,
        "calibration_jsons": len(list((R8 / "calibration").glob("*.json"))),
        "threeway_checked": len(trials),
        "threeway_ok": len(trials) - len(bad),
        "note": "data/diag/summary/command 各 63 = 两批 30 trials（60）+ 3 个 anchor 目录；"
                "threeway_checked 只含注入臂 60 个（A0 按预注册排除，其 diag.gain=0.0）",
    }

    # ---- wall clock -------------------------------------------------------
    # 采集链 END 固定为 03:23:25（后台作业输出）；result 在 12:49 以改后驱动重跑过
    # report 段（数值不变，仅 DV5/DV6 与 verdict.combined 文本变化），故不用 result mtime。
    t_prereg = (R8 / "PREREG_round8.md").stat().st_mtime
    t_start = pf.stat().st_mtime if pf.exists() else t_prereg
    t_end = datetime(2026, 11, 10, 3, 23, 25).timestamp()
    t_regen = (R8 / "result_round8.json").stat().st_mtime
    wall = {
        "prereg_freeze": datetime.fromtimestamp(t_prereg).strftime("%H:%M:%S"),
        "preflight_start": datetime.fromtimestamp(t_start).strftime("%H:%M:%S"),
        "collection_finished": datetime.fromtimestamp(t_end).strftime("%H:%M:%S"),
        "from_prereg_freeze_s": round(t_end - t_prereg, 1),
        "from_preflight_s": round(t_end - t_start, 1),
        "budget_s": 7200,
        "result_regenerated_at": datetime.fromtimestamp(t_regen).strftime("%Y-%m-%d %H:%M:%S"),
        "note": "采集链 CHAIN START 03:07:46 → END 03:23:25（final p1 + final p2 + report）；"
                "result_round8.json 于 %s 由重出镜像重跑 report 段，数值逐位不变，"
                "仅 DV4/DV5/DV6、driver_versions 与 verdict.combined 文本变化（见 deviations）"
                % datetime.fromtimestamp(t_regen).strftime("%H:%M"),
    }

    res = json.loads((R8 / "result_round8.json").read_text(encoding="utf-8"))
    out = {
        "what": "round8 同注入强度配对（ratio 0.75 / 1.20）的数组清单与冻结件 pins"
                "（PREREG_round8 §10 + addendum_1）",
        "seeds": list(m.SEEDS),
        "arm": run.ARM,
        "batches": [{"point": pt, "tag": cfg["tag"], "ratio_target": cfg["target"],
                     "g_star": json.loads((R8 / "calibration" / ("%s_summary.json" % pt))
                                          .read_text(encoding="utf-8"))["g_star"],
                     "dir": str((R8 / "closed_loop" / run.ARM / cfg["tag"]).relative_to(BASE))
                            .replace("\\", "/"),
                     "eligible_for_branch": res["points"][pt]["eligible_for_branch"],
                     "mismatch": res["points"][pt]["mismatch"],
                     "branch": res["points"][pt]["branch"]}
                    for pt, cfg in run.POINTS.items()],
        "counts": counts,
        "pins": {
            "prereg": pin(R8 / "PREREG_round8.md"),
            "addendum": pin(R8 / "PREREG_round8_addendum_1.md"),
            "weights": pin(m.W_FILE),
            "runner": pin(BASE / "oswam_round8_closedloop.py"),
            "driver": pin(BASE / "oswam_round8_run.py"),
            "manifest_builder": pin(BASE / "oswam_round8_manifest.py"),
            "source_teleop": pin(R8 / "source" / "teleop_m1.py"),
            "source_tasks": pin(R8 / "source" / "w7_2p4c_tasks.py"),
            "result": pin(R8 / "result_round8.json"),
            "final_r075": pin(R8 / "final_r075.json"),
            "final_r120": pin(R8 / "final_r120.json"),
            "anchors_json": pin(R8 / "anchors" / "anchors.json"),
            "cal_p1_summary": pin(R8 / "calibration" / "p1_summary.json"),
            "cal_p2_summary": pin(R8 / "calibration" / "p2_summary.json"),
            "preflight_check": pin(pf),
            "old_weights": pin(BASE / "results/oswam_round1/runs/round2/weights_ep3200.npz"),
            "round5b_result": pin(BASE / "results/oswam_round5b/result_round5b.json"),
            "round5b_manifest": pin(BASE / "results/oswam_round5b/data_sha_round5b.json"),
        },
        "threeway": {
            "rule": "command.json.g == console 的 g= == diag.npz 的 gain（1e-12/1e-9），"
                    "并要求 console 含 weights=f8cd285fa186f33e；A0 diag.gain=0.0 按预注册排除",
            "checked": len(trials),
            "ok": len(trials) - len(bad),
            "bad": bad,
            "all_ok": not bad,
        },
        "strict_rechecks": {
            "evidence_all_ok": {k: v["evidence_all_ok"] for k, v in res["points"].items()},
            "p2_mismatch_from_30trials": res["points"]["p2"]["mismatch"],
            "p2_mismatch_from_calibration": res["points"]["p2"]["calibration_trace"][0]["median_ratio"]
                                            / res["points"]["p2"]["ratio_old_median"] - 1.0,
            "note": "p2 失配用 30 trial 的 ratio 中位重算，未用标定值顶替",
        },
        "driver_provenance": {
            "p1_image": "不可复现：无日志记录驱动 SHA，旧副本已被覆盖；p1 进程 03:07:46 启动、末 trial 03:15:41",
            "p2_and_report_image": "4fbf353190d671bf53d95bf80e28d671de24dc7f35ebfb61a56da882761ca74d",
            "p2_and_report_bytes": 18368,
            "boundary_evidence": "驱动最后写入 03:12:05（mtime）< p2 首 trial command.json mtime 03:15:42，"
                                 "故 p2 与原报告（03:23:25）用 4fbf3531…；p1 的加载镜像早于该边界，不可判定",
            "reissue_image": pin(BASE / "oswam_round8_run.py")["sha256"],
            "reissue_bytes": (BASE / "oswam_round8_run.py").stat().st_size,
            "reissue_role": "见 pins.driver.role（按 mtime 动态生成）",
            "reported_freeze_sha_superseded": "A9A5A0D8…（13,390 B）在链启动前已被后续编辑取代，"
                                              "故「报出的冻结 SHA」≠「采集实际镜像」（见 DV6）",
            "substitute_evidence": "60/60 三处一致；command.json 与 final_r075/final_r120 的 schema "
                                   "在两点全同；weights 前缀唯一 f8cd285f…",
        },
        "files": files,
        "missing": [],
        "criterion": "δpk 用自洽口径 max|thr−mean(thr[-60:])|；summary.dpk_N 为原生字段，仅并列登记",
        "write_scope": "本块只写 results/oswam_round8/** 与项目根 oswam_round8_*.py；round1–round7 只读",
        "wall_clock": wall,
    }

    _drv = BASE / "oswam_round8_run.py"
    _drv_t = datetime.fromtimestamp(_drv.stat().st_mtime).strftime("%H:%M")
    out["pins"]["driver"]["role"] = (
        "%s 写入的重出镜像：仅用于重出 result 与 manifest，未执行任何 trial" % _drv_t)
    out["driver_provenance"]["reissue_role"] = (
        "仅 %s 重出的 result 与 manifest 由它生成，未执行任何 trial" % _drv_t)
    out["pins"]["driver_collection"] = {
        "path": "oswam_round8_run.py",
        "sha256": "4fbf353190d671bf53d95bf80e28d671de24dc7f35ebfb61a56da882761ca74d",
        "bytes": 18368, "exists": False, "historical": True,
        "role": "采集期 p2（首 trial 03:15:42）与原报告（03:23:25）所用镜像；文件已被覆盖，SHA 不可现算",
    }

    miss = [k for k in (out["pins"].values()) if not k["exists"] and not k.get("historical")]
    if miss:
        out["missing"] = [x["path"] for x in miss]

    p = R8 / "data_sha_round8.json"
    p.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[COUNTS] %s" % json.dumps(counts, ensure_ascii=False))
    print("[THREEWAY] %d checked / %d ok / %d bad" % (len(trials), len(trials) - len(bad), len(bad)))
    if bad:
        print("[BAD] %s" % json.dumps(bad[:3], ensure_ascii=False))
    print("[WALL] %s" % json.dumps(wall, ensure_ascii=False))
    print("[MISSING] %s" % out["missing"])
    print("[OUT] %s %d B %s" % (p.name, p.stat().st_size, sha(p)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
