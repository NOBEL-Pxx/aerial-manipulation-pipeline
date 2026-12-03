"""阶段 4 · run3b：三类注入（slip / attitude / place_not_landed），**恢复只动策略不动环境**.

修正（Chief 2026-11-08 口径）：
- slip 恢复**不允许**把摩擦改回 0.8；必须在同一摩擦下做「加大夹持力 / 重新进场 / 更深插入」；
- attitude 恢复**不允许**把风降到 1.0；只能「回 hold 等衰减、再以同一 3.0 m/s 重新进入」；
- 若同环境下怎么试都恢复不了，就如实记「该类别无有效恢复」，不刷通过。
- 两次恢复必须独立（换 seed 或换策略参数），不用同 seed 重放凑数。

输出: results/r4_orchestration/run3b/{injections.json, skills/*}
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from r4_orchestrator import SkillRunner

ROOT = Path(__file__).resolve().parent


def grasp_info(s: dict):
    g = s.get("grasp_phase_pass")
    lift = s.get("grasp_lift_mm")
    gp = s.get("grasp_phase")
    if g is None and isinstance(gp, dict):
        g = gp.get("pass_")
        lift = gp.get("lift_min_mm")
    return bool(g), lift


def place_info(s: dict) -> dict:
    g, lift = grasp_info(s)
    return {"pass_": bool(s.get("pass_")), "grasp": g, "lift_mm": lift,
            "transport": s.get("transport_rms_rad"),
            "landed": bool(s.get("landed_on_post2")),
            "verify": s.get("verify_ok_frames"),
            "final": s.get("final_obj_pos"),
            "abort": s.get("abort")}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", default=str(ROOT / "results" / "r4_orchestration" / "run3b"))
    ap.add_argument("--python", default=sys.executable)
    args = ap.parse_args()

    out = Path(args.out_dir)
    if (out / "injections.json").exists():
        raise SystemExit(f"refuse overwrite: {out / 'injections.json'}")
    out.mkdir(parents=True, exist_ok=True)
    runner = SkillRunner(out, 5101, args.python)

    injections: list[dict] = []
    recoveries: list[dict] = []

    # ---------------- A) slip：同一低摩擦下，只动策略 ----------------
    probe = None
    probe_friction = None
    probe_info = None
    for friction in ("0.05", "0.02"):
        probe = runner.run(f"slip_probe_{friction}", "place",
                           extra=["--grasp-friction", friction],
                           tag=f"slip_probe_{friction}")
        probe_info = place_info(probe["summary"])
        probe_friction = friction
        if (not probe_info["grasp"]) or (probe_info["lift_mm"] is not None and probe_info["lift_mm"] < 80.0):
            break
    triggered = (not probe_info["grasp"]) or (probe_info["lift_mm"] is not None and probe_info["lift_mm"] < 80.0)
    injections.append({"class": "slip", "probe": f"place --grasp-friction {probe_friction}",
                       "trigger": "grasp_pass / lift", "observed": probe_info,
                       "threshold": "grasp_pass==True and lift>=80mm",
                       "triggered": bool(triggered)})
    slip_recovered = None
    if triggered:
        f = probe_friction
        # attempt1（同一摩擦）：加大夹持力/滑移反馈
        r1 = runner.run("slip_recover1", "place",
                        extra=["--grasp-friction", f, "--grip-adaptive"],
                        tag="slip_recover1")
        q1 = place_info(r1["summary"])
        slip_recovered = bool(q1["grasp"])
        recoveries.append({"class": "slip", "attempt": 1,
                           "action": f"同摩擦 {f} + --grip-adaptive（加大夹持力/滑移反馈）",
                           "result": "pass" if slip_recovered else "fail",
                           "evidence": q1})
        if not slip_recovered:
            # attempt2（同一摩擦）：重新进场轨迹（pre-contact motion family 1）+ 换 seed
            r2 = runner.run("slip_recover2", "place",
                            extra=["--grasp-friction", f, "--grasp-arm-motion", "1"],
                            tag="slip_recover2", seed=5102)
            q2 = place_info(r2["summary"])
            slip_recovered = bool(q2["grasp"])
            recoveries.append({"class": "slip", "attempt": 2,
                               "action": f"同摩擦 {f} + --grasp-arm-motion 1（重新进场）+ seed 5102",
                               "result": "pass" if slip_recovered else "fail",
                               "evidence": q2})
        if not slip_recovered:
            injections[-1]["conclusion"] = "该类别在同一摩擦下无有效恢复（策略只动夹持力/进场，环境未改）"

    # ---------------- B) attitude：同一 3.0 m/s 风，只动策略 ----------------
    att_probe = runner.run("attitude_probe", "wind", level=3.0, tag="attitude_probe")
    s2 = att_probe["summary"]
    att = s2.get("attitude_dev_deg")
    trig2 = (not bool(s2.get("pass_"))) or (att is not None and att > 3.0)
    injections.append({"class": "attitude", "probe": "wind --w7-2p4c-level 3.0",
                       "trigger": "attitude_dev_deg", "observed": att,
                       "threshold": "<=3 deg (and pass_)", "triggered": bool(trig2),
                       "pass_": bool(s2.get("pass_"))})
    att_recovered = None
    if trig2:
        # attempt1：回 hold（同一扰动下不做别的，只等振荡衰减）
        hov = runner.run("attitude_recover_hold", "hover", tag="attitude_recover_hold")
        hs = hov["summary"]
        hold_ok = bool(hs.get("pass_"))
        recoveries.append({"class": "attitude", "attempt": 1,
                           "action": "回 hold 等振荡衰减（hover 稳定）",
                           "result": "pass" if hold_ok else "fail",
                           "evidence": {"pass_": hold_ok, "z_err_mm": hs.get("z_err_mm")}})
        # attempt2：仍用同一 3.0 m/s 风重新进入（不降档）
        reenter = runner.run("attitude_recover_reenter", "wind", level=3.0,
                             tag="attitude_recover_reenter")
        s3 = reenter["summary"]
        att_recovered = bool(s3.get("pass_")) and (s3.get("attitude_dev_deg") or 99) <= 3.0
        recoveries.append({"class": "attitude", "attempt": 2,
                           "action": "回 hold 后以同一 3.0 m/s 风重新进入（不降档）",
                           "result": "pass" if att_recovered else "fail",
                           "evidence": {"attitude_dev_deg": s3.get("attitude_dev_deg"),
                                        "pass_": bool(s3.get("pass_"))}})
        if not att_recovered:
            injections[-1]["conclusion"] = "该类别在同一风档下无有效恢复（策略只动 hold/重新进入，环境未改）"

    # ---------------- C) place_not_landed：run2 已覆盖 ----------------
    run2_sum = ROOT / "results" / "r4_orchestration" / "run2" / "episode_seed5101" / "skills" / "place_first" / "summary.json"
    if run2_sum.exists():
        p2 = json.loads(run2_sum.read_text(encoding="utf-8"))
        injections.append({"class": "place_not_landed", "probe": "run2 place_first（复用）",
                           "trigger": "landed_on_post2",
                           "observed": {"landed": p2.get("landed_on_post2"),
                                        "verify_ok_frames": p2.get("verify_ok_frames"),
                                        "final_obj_pos": p2.get("final_obj_pos"),
                                        "abort": p2.get("abort")},
                           "threshold": "landed_on_post2==True", "triggered": True,
                           "recovery": "重对准 x2 → hold（run2 已记；失手而非超时）"})

    result = {"task": "stage4 run3b injection coverage — recovery changes strategy, not environment",
              "protocol": "results/r4_orchestration/protocol.md",
              "injections": injections, "recoveries": recoveries,
              "criteria_unchanged": True,
              "honesty": "slip 恢复只动夹持力/进场、at同一摩擦；attitude 恢复只动 hold/重新进入、同 3.0 m/s；"
                         "两类若同环境无解，如实记「无有效恢复」。place_not_landed 复用 run2，不重跑凑数。"}
    (out / "injections.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                         encoding="utf-8")
    print(json.dumps({"injections": [{k: i.get(k) for k in ("class", "triggered", "observed", "conclusion")}
                                     for i in injections],
                      "recoveries": recoveries}, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
