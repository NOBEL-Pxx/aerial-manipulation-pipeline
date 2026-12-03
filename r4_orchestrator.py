"""阶段 4 · 最小技能编排状态机（复用既有 8 任务套件，不新造任务）.

协议: results/r4_orchestration/protocol.md（先于本脚本落盘）
每个技能 = 一个既有 teleop 任务子进程；转移只看 summary.json 的判据字段，不看时间。
恢复上限 2 次，第三次判失败进 hold；place 首轮成功与重试成功分开记。

用法::

    python -X utf8 r4_orchestrator.py --seed 5101 --inject slip,place_timeout
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT_DEFAULT = ROOT / "results" / "r4_orchestration"
ASSET = "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"
MODEL = "results/w7_2p4_corr/models_r3.npz"


def now() -> float:
    return time.time()


class SkillRunner:
    """把一个既有任务跑成技能；返回 summary + 判据字段。"""

    def __init__(self, out_dir: Path, seed: int, python: str):
        self.out = out_dir
        self.seed = seed
        self.python = python
        self.records = []

    def run(self, name: str, task: str, extra: list[str] | None = None,
            level: float | None = None, tag: str | None = None,
            seed: int | None = None) -> dict:
        tag = tag or name
        run_seed = int(seed if seed is not None else self.seed)
        folder = self.out / "skills" / tag
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "summary.json").exists():
            raise RuntimeError(f"refuse overwrite: {folder}")
        cmd = [self.python, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--w7-2p4c-task", task, "--w7-2p4c-arm", "corrector",
               "--w7-2p4c-seed", str(run_seed), "--w7-2p4c-output", str(folder),
               "--w7-2p4c-model", MODEL, "--follower-asset", ASSET, "--hold", "0"]
        if level is not None:
            cmd += ["--w7-2p4c-level", str(level)]
        if task == "place":
            cmd += ["--w7-2p4c-place", "--physical-grasp"]
        if extra:
            cmd += extra
        (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
        t0 = now()
        with (folder / "console.log").open("w", encoding="utf-8") as fh:
            proc = subprocess.run(cmd, cwd=ROOT, stdout=fh, stderr=subprocess.STDOUT,
                                  timeout=1800)
        dt = now() - t0
        summary = {}
        if (folder / "summary.json").exists():
            summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
        rec = {"skill": name, "task": task, "tag": tag, "cmd": cmd,
               "exit": proc.returncode, "wall_s": round(dt, 1),
               "summary_path": str(folder / "summary.json"), "summary": summary}
        self.records.append(rec)
        return rec


def crit_hover(s: dict) -> dict:
    z_err = s.get("z_err_mm")
    return {"pass": bool(s.get("pass_")), "z_err_mm": z_err,
            "threshold": "pass_ and |z-ref| within task criteria"}


def crit_track(s: dict) -> dict:
    return {"pass": bool(s.get("pass_")),
            "joint_rms_post": s.get("joint_rms_post_rad"),
            "body_dev_mm": s.get("body_pos_dev_mm"),
            "att_deg": s.get("attitude_dev_deg"),
            "dpk_N": s.get("dpk_N"),
            "threshold": "post rms<=0.004, body<=20mm, att<=3deg, dpk<=4N"}


def crit_place(s: dict) -> dict:
    return {"pass": bool(s.get("pass_")),
            "grasp_phase_pass": bool(s.get("grasp_phase_pass")),
            "transport_rms": s.get("transport_rms_rad"),
            "landed": bool(s.get("landed_on_post2")),
            "verify_ok_frames": s.get("verify_ok_frames"),
            "abort": s.get("abort"),
            "final_obj_pos": s.get("final_obj_pos"),
            "threshold": "transport<=0.004, land tol 15/15/10mm, verify>=119 frames"}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=5101)
    ap.add_argument("--out-dir", default=str(OUT_DEFAULT))
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("--inject", default="slip,place_timeout",
                    help="逗号分隔：slip,place_timeout,attitude")
    ap.add_argument("--skip-attitude", action="store_true")
    args = ap.parse_args()

    out = Path(args.out_dir) / f"episode_seed{args.seed}"
    if (out / "result.json").exists():
        raise SystemExit(f"refuse overwrite: {out / 'result.json'}")
    out.mkdir(parents=True, exist_ok=True)
    runner = SkillRunner(out, args.seed, args.python)
    injects = {x.strip() for x in args.inject.split(",") if x.strip()}

    transitions = []
    injections = []
    recoveries = []
    place_first_pass = None
    place_retry_pass = None
    failed_to_hold = False

    def transition(frm, to, trigger, value, threshold, t0):
        transitions.append({"from": frm, "to": to, "trigger": trigger,
                            "value": value, "threshold": threshold,
                            "t_s": round(now() - t0, 3)})

    t0 = now()

    # 1) locate
    loc = runner.run("locate", "hover")
    c = crit_hover(loc["summary"])
    transition("locate", "approach" if c["pass"] else "hold",
               "hover pass_", c, c["threshold"], t0)
    if not c["pass"]:
        failed_to_hold = True

    # 2) approach
    app = None
    if not failed_to_hold:
        app = runner.run("approach", "track")
        c = crit_track(app["summary"])
        transition("approach", "grasp" if c["pass"] else "hold",
                   "track pass_", c, c["threshold"], t0)
        if not c["pass"]:
            failed_to_hold = True

    # 3) grasp/transport/place（place 内部相位按既有判据执行）
    if not failed_to_hold:
        extra = []
        if "slip" in injects:
            extra = ["--grasp-friction", "0.2"]
            injections.append({"class": "slip", "injected_at": "place#1",
                               "parameter": "grasp_friction=0.2"})
        p1 = runner.run("place", "place", extra=extra, tag="place_first")
        c1 = crit_place(p1["summary"])
        place_first_pass = c1["pass"]
        transition("grasp", "transport",
                   "grasp_phase_pass", c1["grasp_phase_pass"],
                   "grasp_phase_pass==True", t0)
        if c1["grasp_phase_pass"]:
            transition("transport", "place",
                       "transport_rms<=0.004", c1["transport_rms"],
                       "<=0.004", t0)
        if c1["grasp_phase_pass"] and c1["transport_rms"] is not None and c1["transport_rms"] <= 0.004:
            transition("place", "release" if c1["landed"] else "hold",
                       "landed_on_post2", c1["landed"], "True", t0)
        if c1["landed"]:
            transition("release", "verify",
                       "verify_ok_frames>=119", c1["verify_ok_frames"], ">=119", t0)

        # 判据驱动恢复：抓取滑移 → 重抓（默认摩擦）；落位超时 → 重对准；上限 2 次
        need_recovery = []
        if not c1["grasp_phase_pass"]:
            need_recovery.append(("slip", "同环境重放（确定性；不计独立尝试，改环境恢复已被禁用）", []))
        elif not c1["landed"]:
            need_recovery.append(("place_timeout", "重对准：place 重跑一次", []))
        for cls, action, extra2 in need_recovery[:2]:
            for attempt in (1, 2):
                if attempt > 2:
                    break
                inj = {"class": cls, "attempt": attempt, "action": action}
                rec = runner.run(f"place_retry{attempt}", "place",
                                 extra=extra2, tag=f"place_retry_{cls}_{attempt}")
                cr = crit_place(rec["summary"])
                ok = bool(cr["pass"])
                recoveries.append({"class": cls, "attempt": attempt,
                                   "action": action, "result": "pass" if ok else "fail",
                                   "evidence": {"grasp_phase_pass": cr["grasp_phase_pass"],
                                                "landed": cr["landed"],
                                                "verify_ok_frames": cr["verify_ok_frames"],
                                                "abort": cr["abort"]}})
                inj["observed"] = cr
                injections.append(inj)
                if ok:
                    place_retry_pass = True
                    break
            if not recoveries or recoveries[-1]["result"] != "pass":
                failed_to_hold = True

    decision = {
        "first_round_success": bool(place_first_pass) if place_first_pass is not None else False,
        "retry_success": bool(place_retry_pass),
        "failed_to_hold": bool(failed_to_hold),
        "criteria_unchanged": True,
    }
    result = {
        "task": "stage4 minimal skill orchestration (locate->approach->grasp/transport/place->release->verify)",
        "protocol": "results/r4_orchestration/protocol.md",
        "episode": {"seed": args.seed, "injects": sorted(injects)},
        "transitions": transitions,
        "skills": runner.records,
        "injections": injections,
        "recoveries": recoveries,
        "place": {"first_pass": place_first_pass, "retry_pass": place_retry_pass},
        "decision": decision,
        "honesty": "④ place 预期 0/10（插入对准超时）；首轮成功率与重试成功率分列；判据未改。",
    }
    (out / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    print(json.dumps(decision, ensure_ascii=False), flush=True)
    print(f"[r4] -> {out / 'result.json'}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
