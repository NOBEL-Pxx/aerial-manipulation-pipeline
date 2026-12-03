# -*- coding: utf-8 -*-
"""oswam_round3_prepare.py -- round3 数据/模型/资产冻结（阶段 2 第一步）

依据：results/oswam_round3/PREREG_round3.md v6（21,398 B / F2272820…，Judger「开」+ Chief 冻结）
落盘：results/oswam_round3/data_sha_round3.json

内容（全 python 现算，不手写）：
  - PREREG 自身（自指不写，只记字节数；SHA 由外部记录）
  - round2 选中权重 weights_ep3200.npz（B7B77754…，冻结）
  - 18 条语料 pin：seed 1106/1107/1108/3906–3911 的 long_steps.npz + schema.json
  - 0° 资产 assets/mounted_arl_so101_down_axis_x_candidate.usda
  - round1/round2 七件冻结件（只读证明）
  - round3 三个脚本自身
  - seeds 5101–5130 清单
本脚本不训练、不跑仿真；只读 + 哈希。
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
R1 = BASE / "results" / "oswam_round1"
R3 = BASE / "results" / "oswam_round3"
E2 = BASE / "results" / "causal_yaw90_e2"
HO = BASE / "results" / "w7_heldout"

CORPUS_SEEDS = (1106, 1107, 1108, 3906, 3907, 3908, 3909, 3910, 3911)
SEEDS_CLOSED_LOOP = list(range(5101, 5131))

FROZEN_ROUND12 = [
    "results/oswam_round1/PREREG.md",
    "results/oswam_round1/data_sha.json",
    "results/oswam_round1/slice_check.json",
    "results/oswam_round1/result.json",
    "results/oswam_round1/PREREG_v4_2.md",
    "results/oswam_round1/data_sha_v4_2.json",
    "results/oswam_round1/result_round2.json",
    "results/oswam_round1/runs/round2/weights_ep3200.npz",
]

ROUND3_SCRIPTS = [
    "oswam_round3_prepare.py",
    "oswam_round3_arrays.py",
    "oswam_round3_closedloop.py",
]


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def entry(rel: str) -> dict:
    p = BASE / rel
    if not p.exists():
        return {"path": rel, "exists": False}
    return {"path": rel, "exists": True, "bytes": p.stat().st_size, "sha256": sha256(p)}


def main() -> int:
    prereg = R3 / "PREREG_round3.md"
    if not prereg.exists():
        print("ABORT: PREREG_round3.md 不存在")
        return 1
    prereg_sha = sha256(prereg)
    print("[PREREG] %d B  %s" % (prereg.stat().st_size, prereg_sha))

    files = {}
    # 语料 18 条（9 seed × 2）
    for s in CORPUS_SEEDS:
        d = (E2 if s in (1106, 1107, 1108) else HO) / ("seed_%d" % s)
        for name in ("long_steps.npz", "schema.json"):
            rel = str((d / name).relative_to(BASE)).replace("\\", "/")
            files[rel] = entry(rel)
    # 资产
    files["assets/mounted_arl_so101_down_axis_x_candidate.usda"] = entry(
        "assets/mounted_arl_so101_down_axis_x_candidate.usda")
    # round1/round2 冻结件
    for rel in FROZEN_ROUND12:
        files[rel] = entry(rel)
    # round3 脚本（若已存在）
    for rel in ROUND3_SCRIPTS:
        files[rel] = entry(rel)

    missing = [r for r, e in files.items() if not e.get("exists")]
    corpus = {r: e for r, e in files.items() if r.startswith(("results/causal_yaw90_e2/", "results/w7_heldout/"))}
    corpus_bad = [r for r, e in corpus.items() if not e.get("exists")]

    doc = {
        "what": "round3 数据/模型/资产冻结（PREREG_round3 v6 §9；阶段 2 第一件）",
        "algo": "sha256",
        "prereg": {"path": "results/oswam_round3/PREREG_round3.md",
                   "bytes": prereg.stat().st_size,
                   "sha256": prereg_sha,
                   "note": "自指条目不计入 files（本文件不在其中）"},
        "weights": {"path": "results/oswam_round1/runs/round2/weights_ep3200.npz",
                    "bytes": (R1 / "runs/round2/weights_ep3200.npz").stat().st_size,
                    "sha256": sha256(R1 / "runs/round2/weights_ep3200.npz"),
                    "frozen": "round2 选中权重，round3 零训练直接复用"},
        "asset_0deg": files["assets/mounted_arl_so101_down_axis_x_candidate.usda"],
        "corpus_entries": len(corpus),
        "corpus_missing": corpus_bad,
        "seeds_closed_loop": SEEDS_CLOSED_LOOP,
        "seeds_note": "5101–5130 共 30 个；5101 为冒烟 seed，通过即计入正式 30、不重跑",
        "frozen_round12": {r: files[r] for r in FROZEN_ROUND12},
        "round3_scripts": {r: files.get(r) for r in ROUND3_SCRIPTS},
        "files": files,
        "missing_files": missing,
    }
    out = R3 / "data_sha_round3.json"
    out.write_text(json.dumps(doc, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("[OUT] data_sha_round3.json %d B  %s" % (out.stat().st_size, sha256(out)))
    print("[CHECK] corpus entries=%d missing=%d | all missing=%d"
          % (len(corpus), len(corpus_bad), len(missing)))
    if missing:
        print("[MISSING]", missing)
    return 0 if not corpus_bad else 1


if __name__ == "__main__":
    raise SystemExit(main())
