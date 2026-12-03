"""为碰撞注入实验生成 data_sha.json（四件套之四）。只读，不改任何产物。"""

import hashlib
import json
from pathlib import Path

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
PRE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115")

TARGETS = {
    "prereg": [PRE / "PREREG.md"],
    "split_spec": [PRE / "SPLIT_SPEC.md"],
    "acceptance": [PRE / "acceptance.md"],
    "scripts": [PRE / "analyze_s2.py", PRE / "collision_matrix.py", PRE / "data_sha.py"],
    "s2_primary": sorted((ROOT / "collision_S2_static").glob("*.*")),
    "s2_replica": sorted((ROOT / "collision_S2_visual").glob("*.*")),
    "s2_final": sorted((ROOT / "collision_S2_final").glob("*.*")),
    "positive_run10": sorted((ROOT / "isaac_accept_run10").glob("*.*")),
    "positive_run11": sorted((ROOT / "isaac_accept_run11").glob("*.*")),
}


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    out = {}
    for group, files in TARGETS.items():
        entries = {}
        for f in files:
            if f.is_file():
                entries[f.name] = {"bytes": f.stat().st_size, "sha256": sha(f)}
        out[group] = entries

    (ROOT / "collision_S2_static" / "data_sha.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    (PRE / "data_sha.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")

    for group, entries in out.items():
        print(f"[{group}] {len(entries)} files")
        for name, meta in entries.items():
            print(f"   {name:28s} {meta['bytes']:>9d}  {meta['sha256'][:16]}")


if __name__ == "__main__":
    main()
