# -*- coding: utf-8 -*-
import sys, re, textwrap
p = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex"
t = open(p, encoding="utf-8").read()
keys = sys.argv[1:]
for k in keys:
    i = t.find(k)
    print("=" * 20, k, "at", i)
    if i < 0:
        continue
    seg = t[max(0, i - 300): i + 900]
    print(textwrap.fill(" ".join(seg.split()), 120))
    print()
