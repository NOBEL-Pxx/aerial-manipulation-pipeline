# -*- coding: utf-8 -*-
"""run_w7_2p5_sweep.py -- 2.5 因果先验正则消融批量驱动（suite / budget / ood）

协议：results/w7_2p5_prior_ablation/protocol.md（冻结 SHA f0b9cf94…）。
- suite：⑥ 任务配置（t2/t1 clean/t1 rand/t6/t7/t8）× 先验臂 {causal A, learned C}
  × 10 trials（2.4c 同 seeds/轨迹/判据，60 Hz 重规划）；B 臂 = r3 z=0 冻结行。
- budget：N∈{1,2,4,8} 预算模型 × 三臂 A/B/C × t2 clean × 10 trials。
- ood：t2 clean、OOD-1 amp0.03 / OOD-2 freqs 1.1–1.9 Hz × A/C × 5 trials。
- 聚合：result_<mode>.json（新 schema；B 冻结行对照 + 门槛 per protocol §3.4）。
拒绝覆盖：summary.json 已存在即报错。
"""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p5_prior_ablation"
MODEL_R3 = ROOT / "results" / "w7_2p4_corr" / "models_r3.npz"
SEEDS_T2 = [5101, 5102, 5103, 5104, 5105, 5106, 5107, 5108, 5109, 5110]
SEEDS_T1 = [5141, 5142, 5143, 5144, 5145, 5146, 5147, 5148, 5149, 5150]
SEEDS_T678 = [5111, 5112, 5113, 5114, 5115, 5116, 5117, 5118, 5119, 5120]
SEEDS_OOD = [5101, 5102, 5103, 5104, 5105]
WIND_TIERS = [0.5, 1.0, 1.5, 2.0]
PAY_TIERS = [100.0, 150.0]
ACT_TIERS = [0.85, 0.9]
ARMS = {"causal": "causal", "learned": "learned"}
# 合同冻结 B 行（r3 z=0，2.4c/2.4b 冻结；④⑤ 缺口按协议 §3.4 注记）
B_FROZEN = {"t1_clean": 10, "t1_rand": 7, "t2_clean": 10,
            "t6": 10, "t7": 10, "t8": 10, "t4": 0, "t5": None, "t3": 10}


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def sample_dist(seed):
    fam = seed % 3
    if fam == 0:
        return "wind", WIND_TIERS[seed % len(WIND_TIERS)]
    if fam == 1:
        return "payload", PAY_TIERS[seed % len(PAY_TIERS)]
    return "act", ACT_TIERS[seed % len(ACT_TIERS)]


def run_trial(folder, args):
    folder.mkdir(parents=True, exist_ok=True)
    if (folder / "summary.json").exists():
        raise RuntimeError("Refusing overwrite: " + str(folder))
    cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless"]
    cmd += args
    cmd += ["--follower-asset",
            "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
            "--hold", "0"]
    (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    with (folder / "console.log").open("w", encoding="utf-8") as log:
        r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                           timeout=1800)
    ok = (folder / "summary.json").exists()
    print(json.dumps(dict(folder=str(folder.relative_to(OUT)), exit=r.returncode,
                          complete=ok)), flush=True)
    if not ok:
        raise RuntimeError(str(folder) + " failed (no summary)")


def agg_config(base, arm_labels, seeds, key="pass_"):
    per = {}
    for arm in arm_labels:
        rows = {}
        for s in seeds:
            p = base / arm / ("seed_%d" % s) / "summary.json"
            if not p.exists():
                continue
            sm = json.loads(p.read_text(encoding="utf-8"))
            rows[str(s)] = dict(pass_=sm.get("pass_"), abort=sm.get("abort"))
        per[arm] = dict(success="%d/%d" % (sum(1 for r in rows.values() if r["pass_"]),
                                           len(rows)),
                        success_rate=(sum(1 for r in rows.values() if r["pass_"])
                                      / max(len(rows), 1)),
                        per_trial=rows)
    return per


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", required=True, choices=["suite", "budget", "ood", "all"])
    a = ap.parse_args()
    assert (OUT / "protocol.frozen.json").exists(), "2.5 协议未冻结"
    modes = ["suite", "budget", "ood"] if a.mode == "all" else [a.mode]
    lam = "0.5"

    if "suite" in modes:
        cfgs = [("t2_clean", ["--w7-2p4c-task", "track"], SEEDS_T2, {}),
                ("t1_clean", ["--w7-2p4c-task", "hover"], SEEDS_T1, {}),
                ("t1_rand", ["--w7-2p4c-task", "hover"], SEEDS_T1, {"rand": True}),
                ("t6", ["--w7-2p4c-task", "wind", "--w7-2p4c-level", "1.0"],
                 SEEDS_T678, {}),
                ("t7", ["--w7-2p4c-task", "payload", "--w7-2p4c-level", "30.0"],
                 SEEDS_T678, {}),
                ("t8", ["--w7-2p4c-task", "act", "--w7-2p4c-level", "0.85"],
                 SEEDS_T678, {})]
        suite = {}
        for cfg, base_args, seeds, extra in cfgs:
            base = OUT / "suite" / cfg
            for pri in ARMS:
                for s in seeds:
                    args = list(base_args) + ["--w7-2p4c-arm", "corrector",
                                              "--w7-2p4c-seed", str(s),
                                              "--w7-2p4c-model", str(MODEL_R3),
                                              "--w7-2p5-prior", pri,
                                              "--w7-2p5-lambda", lam]
                    if extra.get("rand"):
                        d, lv = sample_dist(s)
                        args += ["--w7-2p4c-dist", d, "--w7-2p4c-level", str(lv)]
                    run_trial(base / pri / ("seed_%d" % s),
                              args + ["--w7-2p4c-output",
                                      str(base / pri / ("seed_%d" % s))])
            per = agg_config(base, list(ARMS), seeds)
            suite[cfg] = dict(arms={k: dict(success=v["success"],
                                            success_rate=v["success_rate"])
                                    for k, v in per.items()},
                              frozen_B="%d/10" % B_FROZEN[cfg])
            print(json.dumps({cfg: suite[cfg]}, ensure_ascii=False), flush=True)
        # 门槛：每任务 A ≥ B；套件平均 A 严格>B；A≥C
        gate_rows = {}
        ok_all = True
        for cfg in suite:
            b = B_FROZEN[cfg] / 10.0
            ga = suite[cfg]["arms"]["causal"]["success_rate"] >= b
            gc = suite[cfg]["arms"]["causal"]["success_rate"] >= \
                suite[cfg]["arms"]["learned"]["success_rate"]
            gate_rows[cfg] = dict(A_ge_B=bool(ga), A_ge_C=bool(gc))
            ok_all = ok_all and ga
        meanA = sum(suite[c]["arms"]["causal"]["success_rate"] for c in suite) / len(suite)
        meanB = sum(B_FROZEN[c] / 10.0 for c in suite) / len(suite)
        meanC = sum(suite[c]["arms"]["learned"]["success_rate"] for c in suite) / len(suite)
        gate = dict(per_task_A_ge_B=bool(ok_all),
                    suite_mean_A_gt_B=bool(meanA > meanB),
                    suite_mean_A_ge_C=bool(meanA >= meanC),
                    mean_A=meanA, mean_B=meanB, mean_C=meanC,
                    note_4_5="④ P-hold 专家修正器不在环（三臂等价，引用冻结行 0/10）；"
                             "⑤ 几何缺口未实现（无区分度）",
                    pass_=bool(ok_all and meanA > meanB and meanA >= meanC))
        res = dict(task="2.5 multi-task suite: prior arms vs frozen B rows",
                   created="2026-11-07", lambda_=float(lam), arms=list(ARMS),
                   suite=suite, gates_per_task=gate_rows, gate=gate,
                   assets=dict(r3_sha256=sha256_file(MODEL_R3),
                               protocol_sha256=sha256_file(OUT / "protocol.md"),
                               tasks_module_sha256=sha256_file(
                                   ROOT / "w7_2p4c_tasks.py"),
                               teleop_sha256=sha256_file(ROOT / "teleop_m1.py")),
                   honesty="B rows frozen from 2.4c/2.4b (r3 z=0); A/C = same r3 + "
                           "deterministic prior z=(1-lambda)*a, 60Hz replan; "
                           "suite means exclude 4/5 (documented in gate note)")
        (OUT / "result_suite.json").write_text(json.dumps(res, ensure_ascii=False,
                                                          indent=2), encoding="utf-8")
        print(json.dumps({"suite_gate": gate}, ensure_ascii=False), flush=True)

    if "budget" in modes:
        budget = {}
        for N in (1, 2, 4, 8):
            model = OUT / ("models_b%d.npz" % N)
            assert model.exists(), "缺预算模型: " + str(model)
            base = OUT / "budget" / ("N%d" % N)
            for arm, pri in (("A", "causal"), ("B", "none"), ("C", "learned")):
                for s in SEEDS_T2:
                    run_trial(base / arm / ("seed_%d" % s),
                              ["--w7-2p4c-task", "track", "--w7-2p4c-arm",
                               "corrector", "--w7-2p4c-seed", str(s),
                               "--w7-2p4c-model", str(model),
                               "--w7-2p5-prior", pri, "--w7-2p5-lambda", lam,
                               "--w7-2p4c-output",
                               str(base / arm / ("seed_%d" % s))])
            per = agg_config(base, ["A", "B", "C"], SEEDS_T2)
            budget["N%d" % N] = {k: dict(success=v["success"],
                                         success_rate=v["success_rate"])
                                 for k, v in per.items()}
            print(json.dumps({"budget_N%d" % N: budget["N%d" % N]}), flush=True)
        gate_rows = {}
        for k, v in budget.items():
            gate_rows[k] = dict(A_ge_B=bool(v["A"]["success_rate"] >= v["B"]["success_rate"]),
                                A_ge_C=bool(v["A"]["success_rate"] >= v["C"]["success_rate"]))
        gate = dict(lambda_half_A_ge_B_all=bool(all(r["A_ge_B"] for r in gate_rows.values())),
                    lambda_half_A_ge_C_all=bool(all(r["A_ge_C"] for r in gate_rows.values())),
                    n1_strict=bool(budget["N1"]["A"]["success_rate"]
                                   > budget["N1"]["B"]["success_rate"]))
        gate["pass_"] = bool(gate["lambda_half_A_ge_B_all"] and gate["n1_strict"])
        res = dict(task="2.5 data efficiency: healthy-subset budget models x 3 arms",
                   created="2026-11-07", lambda_=float(lam), budget=budget,
                   gates=gate_rows, gate=gate,
                   honesty="budget models trained on 5201..5201+N-1 healthy windows "
                           "only (no DAgger); B,N=8 != 2.4b r3 (4320)")
        (OUT / "result_budget.json").write_text(json.dumps(res, ensure_ascii=False,
                                                           indent=2), encoding="utf-8")
        print(json.dumps({"budget_gate": gate}, ensure_ascii=False), flush=True)

    if "ood" in modes:
        ood = {}
        specs = {"ood_amp": ["--w7-2p5-amp", "0.03"],
                 "ood_freq": ["--w7-2p5-freqs", "1.1,1.3,1.5,1.7,1.9"]}
        for cfg, extra in specs.items():
            base = OUT / "ood" / cfg
            for arm, pri in (("B", "none"), ("A", "causal"), ("C", "learned")):
                for s in SEEDS_OOD:
                    run_trial(base / arm / ("seed_%d" % s),
                              ["--w7-2p4c-task", "track", "--w7-2p4c-arm",
                               "corrector", "--w7-2p4c-seed", str(s),
                               "--w7-2p4c-model", str(MODEL_R3),
                               "--w7-2p5-prior", pri, "--w7-2p5-lambda", lam]
                              + extra + ["--w7-2p4c-output",
                                         str(base / arm / ("seed_%d" % s))])
            per = agg_config(base, ["B", "A", "C"], SEEDS_OOD)
            ood[cfg] = {k: dict(success=v["success"], success_rate=v["success_rate"])
                        for k, v in per.items()}
            print(json.dumps({cfg: ood[cfg]}), flush=True)
        gate_rows = {c: dict(A_ge_B=bool(ood[c]["A"]["success_rate"]
                                          >= ood[c]["B"]["success_rate"]))
                     for c in ood}
        res = dict(task="2.5 robustness OOD (amplitude x1.5 / frequency extrapolation)",
                   created="2026-11-07", lambda_=float(lam), ood=ood,
                   gates=gate_rows,
                   gate=dict(pass_=bool(all(r["A_ge_B"] for r in gate_rows.values()))),
                   honesty="A/C vs each other (no frozen B row exists for OOD sets); "
                           "if both 0, pre-registered mean_rms<=0.9x rule to be "
                           "computed in README from trial summaries")
        (OUT / "result_ood.json").write_text(json.dumps(res, ensure_ascii=False,
                                                        indent=2), encoding="utf-8")
        print(json.dumps({"ood_gate": res["gate"]}, ensure_ascii=False), flush=True)

    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
