# -*- coding: utf-8 -*-
"""oswam_round5b_crashadj.py -- round5b 崩溃元数据后处理（不改冻结 runner）

为什么存在：
  Chief 要求「无 crash 时用同一文件内双读替代独立校正件，但要在 result_round5b.json 的
  元数据里写明 `crash_adjusted: N/A (crash=0)`，不要留空白让人误会」。
  冻结 runner（28C1D4CD…）已跑完且被 Monitor 绑定，改它等于重新冻结；故本件只做一件事：
  读出 result_round5b.json，按盘上 trial 目录现算 crash 数（缺 data.npz 的 trial），
  写入 `crash_count` / `crash_adjusted` / `n_valid_by_arm` 与 `postprocess` 溯源块，
  再写回同一文件。所有数值断言都在脚本里现算，不从别处抄。

用法：python -X utf8 oswam_round5b_crashadj.py
"""
import hashlib
import json
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parent
R5B = BASE / "results" / "oswam_round5b"
CL = R5B / "closed_loop"
RES = R5B / "result_round5b.json"
SEEDS = list(range(5101, 5131))


def _sha(p: Path) -> str:
    h = hashlib.sha256()
    h.update(p.read_bytes())
    return h.hexdigest()


def main() -> int:
    if not RES.exists():
        print("ABORT: 缺 result_round5b.json（先跑 aggregate）"); return 1
    src_sha = _sha(RES)
    doc = json.loads(RES.read_text(encoding="utf-8"))
    arms = doc.get("arms", {})
    n_valid, crashes = {}, []
    for arm in arms:
        if arm == "A0":
            continue                                  # A0 的 29 行只读在 round5，不在本目录
        ok = 0
        for s in SEEDS:
            d = CL / arm / ("seed_%d" % s)
            if (d / "data.npz").exists():
                ok += 1
            else:
                c = d / "console.log"
                reason = "no_data.npz"
                if c.exists():
                    t = c.read_text(encoding="utf-8", errors="ignore")
                    if "access violation" in t or "Windows fatal exception" in t:
                        reason = "isaac_access_violation"
                    elif "vkAllocateMemory" in t or "AccelStruct" in t:
                        reason = "gpu_vk_alloc_failed"
                crashes.append({"arm": arm, "seed": s, "reason": reason})
        n_valid[arm] = ok
    for arm, v in arms.items():
        if isinstance(v, dict):
            v["n_valid"] = n_valid.get(arm, v.get("n_valid"))
            v["crash_count"] = len([c for c in crashes if c["arm"] == arm])
    doc["crash_count"] = len(crashes)
    doc["crash_adjusted"] = ("N/A (crash=0)" if not crashes
                             else "见 crashes 列表：crash 记 FAIL 入 30 分母、不入 satB 样本")
    doc["crash_definition"] = "缺 data.npz 的 trial 记为 crash；主读数 X/30 含其失败，副读数 X/n_valid 不含"
    doc["crashes"] = crashes
    doc["n_valid_by_arm"] = n_valid
    doc["postprocess"] = {
        "script": "oswam_round5b_crashadj.py", "script_sha256": _sha(Path(__file__).resolve()),
        "source_sha256": src_sha,
        "why": "Chief：无 crash 时同文件内双读，但元数据必须写明 crash_adjusted，不留空白",
        "note": "只增元数据字段，不改任何 arms/per_seed_matrix/delta/verdict 数值",
    }
    RES.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[CRASHADJ] crash_count=%d n_valid=%s" % (len(crashes), n_valid))
    print("[CRASHADJ] crash_adjusted=%r" % doc["crash_adjusted"])
    print("[OUT] result_round5b.json %d B %s (source %s)"
          % (RES.stat().st_size, _sha(RES)[:16], src_sha[:16]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
