from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
t = p.read_text(encoding="utf-8")

a = ("The ledger closes before the count: 32{,}526 recorded frames give 32{,}521 pairs, and 1{,}888 "
     "of them begin without a permit---before the first certificate is issued, or under a refusal, "
     "which certifies nothing and holds 1{,}890 frames; 19 of the 1{,}293 certificates never start "
     "a tested pair, being superseded inside one interval or governing only refusals. The remaining "
     "30{,}633 pairs are tested, 1{,}274 of them spanning a switch and each read against the "
     "certificate in force at the start, since that certificate governs the motion until its "
     "successor is issued. Over the 30{,}633 the sweep leaves the certificate on 1")
b = ("The ledger closes before the count: 32{,}526 recorded frames give 32{,}521 pairs, 1{,}888 of "
     "which begin without a permit---before the first issue, or under a refusal, which certifies "
     "nothing and holds 1{,}890 frames; of the 1{,}293 certificates, 1{,}277 ever permit a frame and "
     "16 never do, refusals whose index in the sequence is never skipped; and the 1{,}277 give "
     "1{,}274 handovers across five runs, two of them re-entries after a refusal. The 30{,}633 "
     "tested pairs, 1{,}274 at a handover, are each read against the certificate in force at the "
     "start, since that certificate governs the motion until its successor is issued. Over them the "
     "sweep leaves the certificate on 1")
assert t.count(a) == 1, t.count(a)
t = t.replace(a, b)

a2 = ("it returns the identical verdict at both radii on every frame that carries a certificate---"
      "30{,}996 of the 32{,}526, at 1{,}277 distinct certificates")
b2 = ("it returns the identical verdict at both radii on every frame that carries a permit---"
      "30{,}636 of the 32{,}526, at 1{,}277 distinct certificates")
assert t.count(a2) == 1, t.count(a2)
t = t.replace(a2, b2)

p.write_text(t, encoding="utf-8")
print("ok", len(t))
