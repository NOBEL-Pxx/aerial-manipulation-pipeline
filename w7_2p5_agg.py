# -*- coding: utf-8 -*-
"""w7_2p5_agg.py -- 2.5 离线聚合（不跑新 trial）：OOD result.json + 全维度明细表

只读已有 summary.json，写 result_ood.json（若缺）与 result_details.json（各臂
mean rms/pos/att/dpk，供 README 数字表）；拒绝覆盖已存在的非空 aggregation。
"""
import json
import os
import sys

OUT = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\w7_2p5_prior_ablation"
OOD_CFGS = {"ood_amp": 5, "ood_freq": 5}
SUITE_CFGS = ["t2_clean", "t1_clean", "t1_rand", "t6", "t7", "t8"]
BUDGETS = ["N1", "N2", "N4", "N8"]


def load(p):
    if not os.path.exists(p):
        return None
    return json.load(open(p, encoding="utf-8"))


def stats(rows):
    n = len(rows)
    if n == 0:
        return None
    # t1（悬停）summary 用 arm_rms_rad；其余任务用 joint_rms_rad。补聚合避免
    # result_details 里 t1 的 mean_rms=0、README 数字无权威文件（Judger 复核 3-2）。
    arm_vals = [r["arm_rms_rad"] for r in rows if r.get("arm_rms_rad") is not None]
    d = dict(n=int(n),
             success=int(sum(1 for r in rows if r.get("pass_"))),
             mean_rms=sum(r.get("joint_rms_rad") or 0 for r in rows) / n,
             mean_rms_post=sum(r.get("joint_rms_post_rad") or 0 for r in rows) / n,
             mean_pos_mm=sum(r.get("body_pos_dev_mm") or 0 for r in rows) / n,
             mean_att_deg=sum(r.get("attitude_dev_deg") or 0 for r in rows) / n,
             mean_dpk=sum(r.get("dpk_N") or 0 for r in rows) / n)
    if arm_vals:
        d["mean_arm_rms_rad"] = sum(arm_vals) / len(arm_vals)
    return d


def trial_rows(base, arm, seeds):
    rows = []
    for s in seeds:
        p = os.path.join(base, arm, "seed_%d" % s, "summary.json")
        sm = load(p)
        if sm:
            rows.append(sm)
    return rows


def main():
    # --details-only：只重算 result_details（补 t1 arm_rms_rad 聚合用）；OOD 已有
    # 冻结结果，默认仍拒绝覆盖、需显式跳过。
    details_only = "--details-only" in sys.argv
    # ---- OOD ----
    if not details_only:
        ood = {}
        for cfg, nseeds in OOD_CFGS.items():
            base = os.path.join(OUT, "ood", cfg)
            arms = {}
            for arm in ("B", "A", "C"):
                rows = trial_rows(base, arm, [5101, 5102, 5103, 5104, 5105][:nseeds])
                st = stats(rows)
                if st:
                    arms[arm] = dict(success="%d/%d" % (st["success"], st["n"]),
                                     success_rate=st["success"] / st["n"],
                                     mean_joint_rms_rad=st["mean_rms"],
                                     mean_body_pos_dev_mm=st["mean_pos_mm"],
                                     mean_attitude_dev_deg=st["mean_att_deg"])
            ood[cfg] = dict(arms=arms)
        # ---- 循环外聚合（修复：写盘块曾在循环内，第二个 cfg 触发覆盖保护）----
        gate = {c: dict(A_ge_B=bool(ood[c]["arms"]["A"]["success_rate"]
                                    >= ood[c]["arms"]["B"]["success_rate"]))
                for c in ood}
        fallback = {}
        for c in ood:
            a = ood[c]["arms"].get("A"), ood[c]["arms"].get("B")
            if a[0] and a[1] and a[0]["success_rate"] == 0 and a[1]["success_rate"] == 0:
                fallback[c] = dict(mean_rms_A=a[0]["mean_joint_rms_rad"],
                                   mean_rms_B=a[1]["mean_joint_rms_rad"],
                                   gain_10pct=bool(a[0]["mean_joint_rms_rad"]
                                                  <= 0.9 * a[1]["mean_joint_rms_rad"]))
        res = dict(task="2.5 robustness OOD (amp x1.5 / freq extrapolation)",
                   created="2026-11-07", lambda_=0.5, ood=ood, gates=gate,
                   fallback_rms_compare=fallback,
                   gate=dict(pass_=bool(all(v["A_ge_B"] for v in gate.values()))),
                   honesty="A/B/C = prior arm / corrector alone / learned prior; "
                           "no frozen B row for OOD; same seeds/trajectory family")
        p = os.path.join(OUT, "result_ood.json")
        if os.path.exists(p):
            raise RuntimeError("Refusing overwrite: " + p)
        json.dump(res, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
        print("### ood saved:", json.dumps(res["gate"], ensure_ascii=False))

    # ---- details: suite + budget per-arm mean metrics ----
    det = {"suite": {}, "budget": {}}
    for cfg in SUITE_CFGS:
        base = os.path.join(OUT, "suite", cfg)
        det["suite"][cfg] = {}
        for arm in ("causal", "learned"):
            rows = trial_rows(base, arm, list(range(5101, 5111)) if cfg.startswith("t2")
                              else (list(range(5141, 5151)) if cfg.startswith("t1")
                                    else list(range(5111, 5121))))
            st = stats(rows)
            if st:
                det["suite"][cfg][arm] = st
    for b in BUDGETS:
        base = os.path.join(OUT, "budget", b)
        det["budget"][b] = {}
        for arm in ("A", "B", "C"):
            st = stats(trial_rows(base, arm, list(range(5101, 5111))))
            if st:
                det["budget"][b][arm] = st
    p = os.path.join(OUT, "result_details.json")
    json.dump(det, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    print("### details saved")
    print("### DONE")


if __name__ == "__main__":
    main()
