"""阶段 4 返工：三类注入的恢复重做（v2，判据只读、环境不改）。

三类处理口径（对应 Judger 第 3、4、5 条与 Chief 的「物理上介入不了就写策略未介入」）：

1. slip（payload 0.2 kg）——**策略未介入**，不重跑：
   run3b/run3c 三条 run 的 approach_trace/contact_torque/data.npz 逐位相同
   （SHA 93CED0BC…/88026772…/671A20FD…），`--grip-adaptive` 与
   `--grasp-arm-motion 1` 都没进物理；而本轮不改 1.7 探针源码（0° 扫描正用同一份），
   所以没有可宣称的「策略介入」。附解析不可行性证明。

2. attitude（wind 3.0 m/s，probe att 5.593°>3°）——两条真恢复：
   ① 同风档 hover（`--w7-2p4c-dist wind --w7-2p4c-level 3.0`），验证同扰动下能稳住；
   ② 同风档 + 真换策略：`--w7-2p4c-arm phasegate --w7-2p4c-gate recover-expert`
      （扰动窗 ONSET..POST 内交给 P 专家，控制律切换，环境不变）。

3. place（landed=false）——**无可用参数，改名「重放」**：
   `run_place` 里运输/对准/下降/释放全部硬编码，没有 CLI 可调；两次「重对准」是逐字同命令，
   记「重放」，不作有效恢复。

输出：results/r4_orchestration/recovery_v2/（新目录，拒绝覆盖）
"""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ASSET90 = "assets/mounted_arl_so101_down_yaw_m90_candidate.usda"
MODEL = "results/w7_2p4_corr/models_r3.npz"
PROBE_ATT = "results/r4_orchestration/run3b/skills/attitude_probe"
SLIP_RUNS = [
    "results/r4_orchestration/run3c/slip_mass_probe",
    "results/r4_orchestration/run3c/slip_recover_adaptive",
    "results/r4_orchestration/run3c/slip_recover_approach",
]


def sha256(path: Path) -> str | None:
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None


def npz_shas(folder: Path) -> dict:
    """递归收 npz（place 任务的 1.7 相写在 grasp_phase/ 子目录里）。"""
    out = {}
    for p in sorted(folder.rglob("*.npz")):
        out[str(p.relative_to(folder)).replace("\\", "/")] = sha256(p)
    return out


def run_skill(py: str, out: Path, tag: str, args: list[str]) -> dict:
    folder = out / "skills" / tag
    folder.mkdir(parents=True, exist_ok=True)
    if (folder / "summary.json").exists():
        raise RuntimeError(f"refuse overwrite: {folder}")
    cmd = [py, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--follower-asset", ASSET90, "--hold", "0",
           "--w7-2p4c-model", MODEL, "--w7-2p4c-seed", "5101",
           "--w7-2p4c-output", str(folder)] + args
    (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    t0 = time.time()
    with (folder / "console.log").open("w", encoding="utf-8") as fh:
        rc = subprocess.run(cmd, cwd=ROOT, stdout=fh,
                            stderr=subprocess.STDOUT, timeout=2700).returncode
    summary = {}
    if (folder / "summary.json").exists():
        summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    return {"skill": tag, "cmd": cmd, "exit": rc,
            "wall_s": round(time.time() - t0, 1),
            "summary": summary, "npz_sha256": npz_shas(folder)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir",
                    default=str(ROOT / "results" / "r4_orchestration" / "recovery_v2"))
    ap.add_argument("--python", default=sys.executable)
    args = ap.parse_args()
    out = Path(args.out_dir)
    if (out / "result.json").exists():
        raise SystemExit(f"refuse overwrite: {out / 'result.json'}")
    out.mkdir(parents=True, exist_ok=True)
    py = args.python

    # ---- 1. slip：只做证据汇总（不重跑）----
    slip_npz = {Path(d).name: npz_shas(ROOT / d) for d in SLIP_RUNS}
    slip_shas = [v.get("grasp_phase/approach_trace.npz") for v in slip_npz.values()]
    slip_identical = len(set(slip_shas)) == 1 and slip_shas[0] is not None
    mass, mu, g = 0.2, 0.8, 9.81
    f_need = mass * g / (2 * mu)                 # 每指所需法向力
    tau_peak_02 = 0.04458070542467289            # 0.02 kg 的 tau_lift_peak
    f_peak_02 = 1.0368224382400513               # 0.02 kg 的 force_peak
    tau_need = tau_peak_02 * (f_need / f_peak_02)  # 按力线性外推的力矩
    tau_max = 0.05
    slip_block = {
        "status": "策略未介入",
        "runs": slip_npz,
        "npz_identical_across_attempts": bool(slip_identical),
        "reason": ("两次尝试（--grip-adaptive；--grasp-arm-motion 1 + seed 5102）的 "
                   "approach_trace/contact_torque/data.npz 与注入探针逐位相同 → 参数没有进物理，"
                   "不能记「两种策略都失败」。"),
        "feasibility": {
            "injected_mass_kg": mass, "mu": mu,
            "force_per_finger_needed_N": round(f_need, 4),
            "force_peak_baseline_N": round(f_peak_02, 4),
            "tau_peak_baseline_Nm": round(tau_peak_02, 6),
            "tau_estimate_at_0p2kg_Nm": round(tau_need, 6),
            "tau_max_Nm": tau_max,
            "observed_tau_Nm": 0.05073064480684663,
            "note": ("0.2 kg 每指需 1.226 N 法向力（×1.18 基线峰值）；按力矩随力线性外推得 "
                     "0.0527 N·m，与实测 0.05073 N·m 一致，均超预注册 0.05 N·m 上限。"
                     "提高夹持力→力矩更大；降低夹持力→静摩擦不足（2μF=1.66 N<mg=1.96 N）会滑移。"
                     "该注入下不存在可行策略，重跑无意义。"),
        },
        "next_step": ("若要真做策略介入，需给 grasp_1p7 增加夹持策略旋钮（闭合量/插入深度）；"
                      "本轮不动该探针——0° 六行扫描正使用同一份源码。"),
    }

    # ---- 2. attitude：两条真恢复 ----
    att_probe = {}
    pdir = ROOT / PROBE_ATT
    if (pdir / "summary.json").exists():
        ps = json.loads((pdir / "summary.json").read_text(encoding="utf-8"))
        att_probe = {"pass_": ps.get("pass_"),
                     "attitude_dev_deg": ps.get("attitude_dev_deg"),
                     "onset": ps.get("onset"), "npz_sha256": npz_shas(pdir)}
    att1 = run_skill(py, out, "attitude_recover_hover_wind3",
                     ["--w7-2p4c-task", "hover", "--w7-2p4c-arm", "corrector",
                      "--w7-2p4c-dist", "wind", "--w7-2p4c-level", "3.0"])
    att2 = run_skill(py, out, "attitude_recover_phasegate_expert",
                     ["--w7-2p4c-task", "wind", "--w7-2p4c-arm", "phasegate",
                      "--w7-2p4c-gate", "recover-expert",
                      "--w7-2p4c-level", "3.0"])
    att2_npz = att2.get("npz_sha256") or {}
    att_probe_npz = att_probe.get("npz_sha256") or {}
    differ = {k: (att_probe_npz.get(k) != v) for k, v in att2_npz.items()}
    attitude_block = {
        "probe": att_probe,
        "attempts": [
            {"attempt": 1,
             "action": "同风档 hover（--w7-2p4c-dist wind --w7-2p4c-level 3.0）",
             "kill_switch": "环境未改：风档仍 3.0 m/s（对比旧版无风 hover = 撤环境，已作废）",
             "pass_": (att1.get("summary") or {}).get("pass_"),
             "attitude_dev_deg": (att1.get("summary") or {}).get("attitude_dev_deg"),
             "dist": (att1.get("summary") or {}).get("dist"),
             "summary_full": att1.get("summary"),
             "skill": att1["skill"], "wall_s": att1["wall_s"]},
            {"attempt": 2,
             "action": ("同风档 + 真换策略：arm=phasegate, gate=recover-expert"
                        "（扰动窗内交给 P 专家）"),
             "kill_switch": "环境未改：wind 3.0 m/s；改的是控制律来源",
             "pass_": (att2.get("summary") or {}).get("pass_"),
             "attitude_dev_deg": (att2.get("summary") or {}).get("attitude_dev_deg"),
             "gate": (att2.get("summary") or {}).get("gate"),
             "summary_full": att2.get("summary"),
             "npz_sha256": att2_npz,
             "npz_differs_from_probe": differ,
             "skill": att2["skill"], "wall_s": att2["wall_s"]},
        ],
        "verdict": ("有效恢复：attempt2 在 3.0 m/s 风档下 att 回到 ≤3°"
                    if (att2.get("summary") or {}).get("pass_")
                    else "两次真恢复都失败 → 记「该类别无有效恢复」"),
    }

    # ---- 3. place：改名「重放」 ----
    place_block = {
        "status": "重放（非恢复）",
        "runs": ["results/r4_orchestration/run2/skills/place_retry_place_timeout_1",
                 "results/r4_orchestration/run2/skills/place_retry_place_timeout_2"],
        "reason": ("run_place 的运输/对准/下降/释放全硬编码，没有 CLI 可调参数；"
                   "两次「重对准」是逐字相同命令 → 只能记重放，不作有效恢复。"),
        "next_step": ("要真做重对准，需给 place 增加释放开度/驻留/后撤路径参数并加诊断列；"
                      "属新实验，另起目录。"),
    }

    result = {
        "task": "stage4 recovery v2 — 三类注入恢复重做（环境不改，物理介入可查）",
        "protocol": "results/r4_orchestration/protocol.md",
        "episode": {"seed": 5101, "asset": ASSET90},
        "categories": {"slip": slip_block, "attitude": attitude_block, "place": place_block},
        "decision": {
            "slip": "策略未介入（无有效恢复）",
            "attitude": attitude_block["verdict"],
            "place": "重放（无有效恢复）",
            "environment_unchanged": True,
        },
        "honesty": ("victory 不刷：slip 与 place 都没有可宣称的策略介入，如实写「未介入/重放」；"
                    "attitude 两条均为同风档下的真跑，attempt2 换了控制律来源。"),
    }
    (out / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                     encoding="utf-8")
    print(json.dumps(result["decision"], ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
