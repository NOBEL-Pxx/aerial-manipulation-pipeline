from pathlib import Path

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115")
p = ROOT / "main.tex"
t = p.read_text(encoding="utf-8")


def replace_between(start, end, new, count=1):
    global t
    assert t.count(start) == 1, ("start not unique", start[:60], t.count(start))
    i = t.find(start)
    j = t.find(end, i)
    assert j > i, ("end not found", end[:60])
    j += len(end)
    t = t[:i] + new + t[j:]


def insert_after(anchor, new):
    global t
    assert t.count(anchor) == 1, ("anchor not unique", anchor[:60], t.count(anchor))
    i = t.find(anchor) + len(anchor)
    t = t[:i] + new + t[i:]


# ---- E1: index cost, measured replacement ----------------------------------
replace_between(
    "The cost is in the index rather than the test:",
    "could not afford as written.",
    r"""The cost is in the index rather than the test: rebuilding the cell tree when the certificate
changes costs 30.2\,ms mean and 62\,ms worst, and 20.6\,ms and 28.8\,ms when the same rebuild is
re-run on a later boot, once every 24.7 frames---1.81 control steps per switch, which no amortised
average repairs. Replacing the tree by an occupancy array, updated in place with the cells a
certificate adds and read through the fixed neighbourhood it needs, prices the same 450 switches
at 0.42\,ms mean (p99 1.02, max 5.09), a frame query at 0.019\,ms, and the worst frame at 5.3\,ms
against the 16.67\,ms step; it returns the identical verdict at both radii on 1{,}543 sampled
frames with 0 disagreements, and the switch displaces the body 0.0092\,m mean at the recorded
speeds. The index was the problem, and the repair is a data structure rather than a faster
test.""",
)

# ---- E2: continuous time, segment capsule ---------------------------------
insert_after(
    r"the body comes within a tenth of a millimetre of leaving and does not.",
    r""" That figure is a lattice
reading---the sample's distance to the nearest non-free cell centre---and the framewise pass is
not by itself a continuous one between samples. No interpolation is needed to close that gap: for
every consecutive pair inside one certificate, the capsule swept by the body ball over the
segment must lie in known-free, which is stricter than either endpoint. Over 22{,}355 such
segments it leaves the certificate on 0 at $\epsilon=0$ and on 909 at $\epsilon=0.208$\,m---fewer
than the 943 frames, because a certificate switch splits a segment and it is then not
counted---so the body is certified between samples at $\epsilon=0$, and the failures at $0.208$
are the same margin defect and not a sampling artifact.""",
)

# ---- E3: withdrawal paragraph, tolerance of the six -----------------------
replace_between(
    "So 6 of the 33 are demonstrably too late---",
    "while the 27 are",
    r"""So 6 of the 33 were late---a
certified fallback existed, the permit still read \textsc{clear}, and flying on spent
it---while the 27 are""",
)

insert_after(
    "all 27 sit in the two frontier passages the containment audit isolates.",
    r""" The certificate those six held is thinner than that sentence suggests, and it is priced by
lengthening the stop by $\delta$ and re-testing the same clause: the 4 states that admit a
certified stop where they are issued tolerate 0.535--0.600\,m of extra stopping distance, while
all 6 earlier states tolerate 1--2\,mm. They are certified on the boundary of the free set; a
stop five millimetres longer would have removed them from it. The brake law was also flown, with
the barrier in place, and it travels less than the fitted closure predicts---0.1775\,m measured
against 0.186 modelled at 0.35\,m/s, 0.3722 against 0.415 at 0.70\,m/s, so 8.5 and 42.8\,mm
conservative---which is what keeps those six certificates alive at the 0.13\,m/s of the recorded
states, a speed no fixture covers. So the missing fallback is real, and the six are too late by
millimetres of model headroom rather than by a demonstrated physical margin.""",
)

# ---- E4: viability kernel, current-map identity ---------------------------
insert_after(
    "The fix is a lookahead that arrives before the stop distance is spent, which this gate has not flown.",
    r""" On
the map in force, $\mathcal{K}_{\mathrm{fb}}(M_t)$ is not a new object: it is the stop clause
this record evaluates cell by cell, and the 1--2\,mm tolerance above is its margin there---so
what the audit prices is the current-map set, and what stays unbuilt is the forward one, which
would need $M_\tau$ for $\tau>t_p$.""",
)

# ---- E5: limitations, two repairs measured off the loop -------------------
insert_after(
    "and not an execution of it.",
    r""" \item \textbf{Both repairs were measured beside the loop, not in it.} The segment test
re-reads recorded frames with the certificate in force at each, and the index figures are a
Python reread of the same log on the same cell grid, so 5.3\,ms is what this implementation costs
outside the flight loop and not a deadline met inside it; no run here issues a prospective
refusal and executes the fallback that follows.""",
)

# ---- E6: abstract ---------------------------------------------------------
insert_after(
    "27 never had it in any frame of the preceding 4\\,s.",
    r""" Between samples the same clause holds over 22{,}355 swept segments at
$\epsilon=0$, and the index that cost 30.2\,ms per switch costs 5.3\,ms at its worst frame when
updated in place, at the same verdicts.""",
)

p.write_text(t, encoding="utf-8")
print("written", len(t))
