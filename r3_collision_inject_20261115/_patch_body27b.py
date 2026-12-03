from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
t = p.read_text(encoding="utf-8")

# 1. index equivalence: sampled -> all frames
old = ("it returns the identical verdict at both radii on 1{,}543 sampled\n"
       "frames with 0 disagreements, and the switch displaces the body 0.0092\\,m mean at the recorded\n"
       "speeds.")
new = ("it returns the identical verdict at both radii on every frame that carries a certificate---"
       "30{,}996 of the 32{,}526, at 1{,}277 distinct certificates, with 0 disagreements and no "
       "difference in the clearance value itself, so the equality is not a coincidence of where "
       "the sign falls---and it does so on the frames the audits above single out: the 943 margin "
       "failures, the 1{,}070 the stop clause refuses and both ends of every handover. The switch "
       "displaces the body 0.0092\\,m mean at the recorded speeds, which is a motion over the 24.7 "
       "frames a certificate lives, not over the 5.3\\,ms the update costs; the cost is measured in "
       "replay, outside the flight loop, and no closed-loop deadline is measured (Sec.~\\ref{sec:lim}).")
assert t.count(old) == 1, ("idx", t.count(old))
t = t.replace(old, new)

# 2. ledger of the handover test
old2 = ("Over every consecutive pair whose start frame carries a certificate---30{,}991 segments, "
        "1{,}272 of them spanning a certificate switch and each tested against the certificate in "
        "force at the start, since that certificate governs the motion until its successor is "
        "issued---the sweep leaves the certificate on 1")
new2 = ("The ledger closes before the count: 32{,}526 recorded frames give 32{,}521 pairs, 1{,}530 "
        "of which begin before any certificate is issued; of the 30{,}991 that do carry one at the "
        "start, 1{,}272 span a switch and are each tested against the certificate in force at the "
        "start, since that certificate governs the motion until its successor is issued; and 16 of "
        "the 1{,}293 certificates never govern a sampled frame, being issued and replaced inside one "
        "16.7\\,ms interval, so no pair exists on which to test them. Over the 30{,}991 the sweep "
        "leaves the certificate on 1")
assert t.count(old2) == 1, ("ledger", t.count(old2))
t = t.replace(old2, new2)

# 3. low-speed conservatism: measurement -> inference with arithmetic
old3 = ("so 8.5 and 42.8\\,mm\nconservative---which is what keeps those six certificates alive at the "
        "0.128--0.134\\,m/s of those states, a speed no fixture covers.")
new3 = ("so 8.5 and 42.8\\,mm\nconservative. The two states sit at 0.128--0.134\\,m/s, which no fixture "
        "covers, so the headroom there is an inference and not a measurement: the fixtures over-predict "
        "by 46 and 103\\,mm per metre of model stop, while the model stop at 0.13\\,m/s is 0.064\\,m, "
        "so even the lower rate puts the conservatism at about 3\\,mm---above the 1--2\\,mm these six "
        "hold. On that arithmetic they are alive by a model condition that the fixtures do not "
        "establish at their own speed, and the 1--2\\,mm is not a physical margin.")
assert t.count(old3) == 1, ("low", t.count(old3))
t = t.replace(old3, new3)

# 4. name the log behind the 108 switches
old4 = ("over 2{,}700 frames, 108 of which carry a certificate switch---an event count and \n"
        "not a deadline-overrun count")
old4b = ("over 2{,}700 frames, 108 of which carry a certificate switch---an event count and not a "
         "deadline-overrun count")
if t.count(old4b) == 1:
    new4b = ("over 2{,}700 frames of the monitor log---a different record from the five audits above, "
             "and 108 of them carry a certificate switch---an event count and not a deadline-overrun count")
    t = t.replace(old4b, new4b)
else:
    print("warn: monitor-log phrase not matched")

p.write_text(t, encoding="utf-8")
print("ok", len(t))
