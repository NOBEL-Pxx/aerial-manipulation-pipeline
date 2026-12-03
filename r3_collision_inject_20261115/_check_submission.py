# -*- coding: utf-8 -*-
"""RSS 投稿合规核查：metadata 匿名性、外链与禁忌标记、机构/地名残留。"""
import re
import sys
import zlib

PDF = sys.argv[1] if len(sys.argv) > 1 else "main.pdf"
TEX = sys.argv[2] if len(sys.argv) > 2 else "main.tex"

raw = open(PDF, "rb").read()

print("=== 1. PDF Info 字典（双盲：不得出现作者/机构）===")
# 找 trailer 里的 /Info N 0 R，然后找对应对象
for m in re.finditer(rb"/(Author|Title|Subject|Creator|Producer|Keywords)\s*\(([^)]*)\)", raw):
    val = m.group(2).decode("latin-1")
    print("  %-10s = %r" % (m.group(1).decode(), val))
if not re.search(rb"/Author\s*\(", raw):
    print("  /Author   = (absent)")

print()
print("=== 2. 解压全部流并搜索禁忌内容 ===")
FORBIDDEN = [
    "Draft", "DRAFT", "To appear", "to appear", "Under review", "Preprint",
    "http://", "https://", "www.", "arxiv.org", "github.com",
    "lzu", "LZU", "yuzhong", "Lanzhou", "LANZHOU",
    "acknowledg", "Acknowledg", "grateful",
    "@",  # 邮箱痕迹
]
texts = []
for m in re.finditer(rb"stream\r?\n(.*?)endstream", raw, re.S):
    blob = m.group(1)
    try:
        d = zlib.decompress(blob)
    except Exception:
        continue
    # 只保留可见文本算子里的字符
    chunks = re.findall(rb"\((?:[^()\\]|\\.)*\)", d)
    for c in chunks:
        s = c[1:-1]
        s = re.sub(rb"\\([()\\])", rb"\1", s)
        texts.append(s.decode("latin-1"))
joined = "\n".join(texts)

hits = {}
for kw in FORBIDDEN:
    for line in joined.splitlines():
        if kw in line:
            hits.setdefault(kw, []).append(line.strip()[:90])
for kw in FORBIDDEN:
    if kw in hits:
        print("  [!] %-12s -> %s" % (kw, hits[kw][:2]))
    else:
        print("  [ok] %-12s absent" % kw)

print()
print("=== 3. TeX 源里的机构/地名/邮箱残留 ===")
tex = open(TEX, encoding="utf-8").read()
for kw in ["lzu", "yuzhong", "Lanzhou", "兰州", "lanzhou", "Lanzhou University",
           "acknowledg", "Acknowledg", "@", "thanks{"]:
    occ = [i for i in range(len(tex)) if tex.startswith(kw, i)]
    if occ:
        for i in occ[:3]:
            line = tex[:i].count("\n") + 1
            print("  [!] %-18s line %d" % (kw, line))
    else:
        print("  [ok] %-18s absent" % kw)

print()
print("=== 4. 页脚/页码痕迹 ===")
# IEEEtran conference 默认无页码；检查是否有 page number 算子
print("  PDF pages confirmed by _count_pages.py separately")
print("=== done ===")
