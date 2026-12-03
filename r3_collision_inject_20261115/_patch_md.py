import pathlib

src = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\research\第二十四轮审稿落实_2026-11-20.md")
dst = pathlib.Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\第二十四轮审稿落实_2026-11-20.md")
t = src.read_text(encoding="utf-8")

old = ("`previous version / earlier version` 一类句子在 `main.tex` 与 `add_contract.tex` 中共改写或删除约 10 处，"
       "改为稳定的方法学陈述（如\"the check listed as missing was run\"、\"the journal replay … is not the cause\"）。"
       "§V-D 的重复计数段改为指向 §VI，省约 90 词。")
new = ("`previous version / earlier version / earlier draft / earlier form` 一类句子在 `main.tex` 与 `add_contract.tex` 中已无残留，"
       "累计改写或删除约 16 处（其中 6 处是全文复查时最后清出的，包括\"an earlier draft of this witness\"改为直接陈述切向制动的物理事实）。"
       "§V-D 的重复计数段改为指向 §VI，省约 90 词。")
assert t.count(old) == 1
t = t.replace(old, new)

old2 = ("- `audit_revocation_witness.py` → `witness true`，0.267 / 0.4495 端点、−0.2450 / −0.0625 圆角、0.9833 对 0.6644 / 0.9090")
new2 = ("- `audit_revocation_witness.py` → `witness true`，0.267 / 0.4495 端点、−0.2450 / −0.0625 圆角、0.9833 对 0.6644 / 0.9090\n\n"
        "补充包内只带 14 个 run 的 `global_frames.jsonl`（另 60 个日志留在飞行机上），因此在包内重跑 `audit_tracking_tube.py` "
        "得到 `runs 14 / 40,679 帧`，横迹最大值 0.2084 m 与随包的 74-run `summary.json` 一致；`runs/*.csv` 覆盖全部 74 个 run。"
        "PDF 已用文本回读核验：19 页、`??` 为 0、上述版本史表述出现次数为 0。")
assert t.count(old2) == 1
t = t.replace(old2, new2)

src.write_text(t, encoding="utf-8")
dst.write_text(t, encoding="utf-8")
print("chars", len(t))
