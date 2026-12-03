from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\add_contract.tex")
t = p.read_text(encoding="utf-8")

a1 = r"On the five gated runs 30{,}996 frames carry a certificate, and on none of them does an occupied cell lie "
assert t.count(a1) == 1
t = t.replace(a1, r"On the five gated runs 30{,}636 frames carry a permit---1{,}890 more sit under a refusal, which "
                  r"certifies nothing---and on none of those frames does an occupied cell lie ")

a2 = r"That reading accepts 29{,}926 of the 30{,}996 frames and "
assert t.count(a2) == 1
t = t.replace(a2, r"That reading accepts 29{,}566 of the 30{,}636 frames and ")

a3 = r"at the body radius it separates 30{,}930 from 30{,}996, a gap of 66"
assert t.count(a3) == 1
t = t.replace(a3, r"at the body radius it separates 30{,}570 from 30{,}636, a gap of 66")
p.write_text(t, encoding="utf-8")
print("contract ok")

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
t = p.read_text(encoding="utf-8")

a4 = ("The ledger closes before the count: 32{,}526 recorded frames give 32{,}521 pairs, 1{,}530 "
      "of which begin before any certificate is issued; of the 30{,}991 that do carry one at the "
      "start, 1{,}272 span a switch and are each tested against the certificate in force at the "
      "start, since that certificate governs the motion until its successor is issued; and 16 of "
      "the 1{,}293 certificates never govern a sampled frame, being issued and replaced inside one "
      "16.7\\,ms interval, so no pair exists on which to test them. Over the 30{,}991 the sweep "
      "leaves the certificate on 1")
b4 = ("The ledger closes before the count: 32{,}526 recorded frames give 32{,}521 pairs, and 1{,}888 "
      "of them begin without a permit---before the first certificate is issued, or under a refusal, "
      "which certifies nothing and holds 1{,}890 frames; 19 of the 1{,}293 certificates never start "
      "a tested pair, being superseded inside one interval or governing only refusals. The remaining "
      "30{,}633 pairs are tested, 1{,}274 of them spanning a switch and each read against the "
      "certificate in force at the start, since that certificate governs the motion until its "
      "successor is issued. Over the 30{,}633 the sweep leaves the certificate on 1")
assert t.count(a4) == 1, t.count(a4)
t = t.replace(a4, b4)
p.write_text(t, encoding="utf-8")
print("main ok")
