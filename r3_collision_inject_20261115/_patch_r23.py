import pathlib, sys

ROOT = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115")
MAIN = ROOT / "main.tex"
CONT = ROOT / "add_contract.tex"

main = MAIN.read_text(encoding="utf-8")
cont = CONT.read_text(encoding="utf-8")


def rep(txt, old, new, tag):
    n = txt.count(old)
    if n != 1:
        sys.exit("tag %s: expected 1 occurrence, found %d" % (tag, n))
    return txt.replace(old, new)


def find_line(lines, prefix, tag):
    hits = [i for i, L in enumerate(lines) if L.startswith(prefix)]
    if len(hits) != 1:
        sys.exit("tag %s: %d hits" % (tag, len(hits)))
    return hits[0]


def paras(txt):
    return txt.split("\n")

# ---------------------------------------------------------------- Table rows + header
main = rep(main,
    "\\textsc{clear} & 1{,}049 & $+0.401$ & $+0.421$ & $+0.440$ & 0 & 0 & 0 \\\\",
    "\\textsc{clear} & 1{,}049 & $+0.401$ & $+0.418$ & $+0.440$ & 0 & 0 & 0 \\\\",
    "tab-clear")
main = rep(main,
    " & iso. & dir. & set & iso. & dir. & set \\\\",
    " & iso. & proj. & set & iso. & proj. & set \\\\",
    "tab-header")

P471 = r"""\emph{The stop term along the horizon.} Obligation (A) charges the braking distance at every station of the horizon and not once at its end, and the record says the change costs nothing: of the 1{,}084 queries 1{,}049 were permitted, 8 blocked, 27 undecidable, and no permitted authorization fails the stationwise form at any station (Table~\ref{tab:horizon}), with a least margin of 0.584\,m at the inscribed radius and 0.401\,m at the worst-case one. Charging the braking interval more honestly is cheaper still, and the readings of Table~\ref{tab:horizon} are that ladder. The scalar one subtracts $c(\|v\|)$ whatever direction the body is moving, which is sufficient and not necessary: a body braking along a wall spends nothing of its wall-normal clearance. The projection is the least sufficient scalar we hold---the along-velocity brake projected onto the surface being approached, $c(\|v\|)\cos\theta$ with $\theta$ the angle between the velocity and the outward normal. The sweep is the term the contract now carries: the set the fallback can reach, $\mathcal{R}_{\mathrm{stop}}$, must be disjoint from the occupied set. Read the record by projection the single violation of the scalar reading survives, $-$0.023 to $-$0.012\,m; read by sweep it turns positive, $+0.003$\,m: the one query the conservative radius refuses is a refusal the gate issued and never flew, so no decision changes under any reading and no permitted authorization is closer than 0.418\,m to a surface. Charging the measured tracking tube of Sec.~\ref{sec:validity}, $\epsilon=0.208$\,m, takes the permitted least margin to $+0.193$\,m and adds violations only among the eight blocked queries (five under the scalar reading, four under the sweep); of the 1{,}049 permitted queries none violates at any radius tested. There is no query whose endpoint passes while an interior station fails, so the endpoint-only reading would have decided every one of them the same way---not because the conditions are equal but because nothing here is fast enough to separate them: the horizon never exceeds 0.883\,m, the speed never exceeds 1.00\,m/s and the clearances never fall below 1.4\,m."""

P473a = r"""A witness that separates endpoint from station can be constructed in closed form, and it is what the conservative form is for. Take a horizon of 1.200\,m with a wall in the plane $y=0$, occupied below it: 0.750\,m of vertical descent along $x=0$ from 1.60\,m clearance to 0.85\,m at 1.00\,m/s heading $(0,-1)$; a quarter circle of radius 0.15\,m, 0.2356\,m of arc, that turns the heading to $(1,0)$ by a clearance of 0.8135\,m; then 0.2144\,m of run along the wall on which the speed falls to 0.10\,m/s---three lengths whose sum is the stated horizon. The endpoint passes with 0.267\,m of margin at the worst-case radius (0.218\,m under the scalar) and 0.4495\,m at the inscribed one. At $s=0.787$\,m, on the fillet, the heading is $(0.244,-0.970)$, the clearance 0.8135\,m and the closing speed 0.9699\,m/s; the fallback brakes along that heading, so the normal room it needs is 1.0539\,m and it has 0.8135---short by 0.2404\,m dead on and 0.2455\,m as a swept body---and the station admits at most 0.668\,m/s at the worst-case radius, 0.919\,m/s at the inscribed one. The station fails under all three readings, so the difference is not an artifact of any one scalar: a revocation arriving there leaves a vehicle that cannot stop before the wall, and the endpoint form had authorized it. The previous version of this witness coasted parallel to the wall before turning, which spends tangential room and not normal room, proved a difference between two scalars and not a contact, and its segments summed to 1.336\,m under a stated horizon of 1.20\,m; both are corrected here. It remains analytic---a wall plane, the measured closure, no cells---and cannot be flown here, where the regime hides the difference rather than emptying it."""

P473b = r"""One surface is not enough, and the reading that consults only the nearest one fails on two. Put the vehicle at the origin at 1.00\,m/s along $+x$, with an occupied half-space beyond $y=+0.50$ and another beyond $x=+0.70$. The nearest surface is the side wall and the velocity is parallel to it, so the closing speed is zero, $c(v_\perp)=0$, and the closing-speed reading passes with $+0.067$\,m of margin; the brake reaches $x=0.645$\,m, 0.178\,m past the 0.467\,m of room in front, and the sweep intersects the front wall by 0.378\,m. The sweep's threshold is $r_{\mathrm{env}}+c(1)=1.078$\,m, so with the front wall moved to 1.20\,m the same geometry passes: the failure belongs to the scalar and not to the sweep, which is why the contract charges the sweep. The counterexample is also why the closing-speed form is not merely insufficient but optimistic: $c$ is convex with $c(0)=0$, so $c(v\cos\theta)\le\cos\theta\,c(v)$, and at 60$^\circ$ the form understates the projected brake by 0.044\,m (0.279 against 0.323). Neither reading carries a surface normal now, and that is deliberate: a normal taken from the nearest point can switch between surfaces inside one horizon, which would make the slack discontinuous at $\Delta v=0$ and break the Lipschitz bound below.

The check that was to stand for the universal clause, $\mathrm{d}_{\min}(\mathcal{S}(\xi_0)\oplus\delta,\mathcal{O}_M)\ge0$, is satisfied by every pair of sets: a distance is non-negative by definition, and a fallback that stops inside a wall has distance zero and passes. Written that way the clause could not fail. It is stated here as the absence of an intersection, $\bigl(\mathcal{S}(\xi_0)\oplus\mathcal{B}_\delta\bigr)\cap\mathcal{O}_M=\varnothing$, equivalently $\operatorname{gap}(\mathcal{S}(\xi_0)\oplus\delta)>0$ with $\operatorname{gap}(X)=\min_{p\in X}\mathrm{d}(p,\mathcal{O}_M)-r_{\mathrm{env}}-\epsilon$ and a strict sign, so that contact reads as a refusal. The same substitution applies to the tube: the distance term is the same gap, and $X\oplus\epsilon\subseteq\mathcal{F}_{\mathrm{cert}}$ becomes $X\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}\subseteq\mathcal{F}_{\mathrm{cert}}$, because the body is not a point and $\epsilon$ is not the body. On the record that correction revokes 37 of the 1{,}049 permitted authorizations at $\epsilon=0.208$\,m (5 at 15\,mm, none without a tube): the cells it newly requires lie inside the body ball and outside the known-free set, which is exactly the evidence the centre-only form never asked for. Three of the eight blocked queries have occupied cells inside that ball at the same radius, which is why the gate's own corridor refused them. (A) and (B) are written that way now."""

P475 = r"""The quantifier is continuous and the audit is discrete, which wants a bound rather than a caveat. Distance to a set is 1-Lipschitz in position, and the stop term is constant along the horizon in the audit, which charges $c(v)$ at the query's speed and holds it: across a station the slack moves by $\Delta s$ and by nothing else, and the continuous minimum is no lower than the stationwise minimum minus that step, the direction that holds. Re-walking the same 1{,}084 horizons at 0.02\,m instead of 0.1\,m gives 49{,}927 stations, the same three counts and the same single violation, so the record's least margin of 0.401\,m is twenty times the step it was measured on and the bound costs 5\% of it. For a trajectory whose speed does change along the horizon the speed term binds, $(0.47+2v/5.7)\,\Delta v$: at the 1.5\,m/s$^2$ this platform decelerates with, a 0.02\,m station at 1\,m/s admits $\Delta v\le0.03$\,m/s, hence 0.025\,m, and position plus speed is 0.045\,m, 11\% of the least margin. The previous form read a normal taken from the nearest surface, so a surface switch inside the horizon made $v_\perp$ jump at $\Delta v=0$ and there was no Lipschitz constant to be had; the sweep has no normal in it, and the bound above is the whole of what the audit needs. What it does not do is certify a speed profile the audit never evaluated: it converts a sampling caveat into a number, under the assumption stated."""

PTUBE = r"""\emph{What the tube is charged on, and how far along the path it is charged.} The radius enters two terms and the record prices both. In the distance term it is charged together with the body, $r_{\mathrm{env}}+\epsilon$; in containment it must be charged the same way, which the audit now does: at $\epsilon=0$, 15\,mm and 0.208\,m the number of permitted authorizations whose body ball leaves the certified free set is 0, 5 and 37 of 1{,}049, while the stop sweep of the same queries intersects nothing at any of the three radii---on this record the sweep is not stricter than the scalar, and the two-surface case above is what separates them. The radius itself is measured, and in two quantities that are not interchangeable. Over 215{,}089 frames of gated cruise in 73 runs the largest distance from the flown position to the commanded path is 0.208\,m, median 0.134\,m; at the same frame the distance from the flown position to the reference it was tracking reaches 1.187\,m, median 0.495\,m, 5.7 times the path figure. The first says how far the body leaves the corridor, the second is what a time-indexed tube would need, and a 5\,m lag on a straight line has zero of the first and 5\,m of the second: $\max_s\|p-p(s)\|$ bounds nothing about $\|p(t)-p_{\mathrm{ref}}(t)\|$, so the smaller number cannot stand for the larger. What makes $\epsilon=0.208$ serviceable is its sign, which the logs also carry: progress relative to the reference never runs ahead of it---largest value $-$0.045\,m, largest lag 2.341\,m, never past the path end by $-$0.288\,m---so the execution sits behind its setpoint, on a station the certificate covers, and the corridor it still has to fly is the corridor certified from that station. The leading case is the one no tube bounds, and (B) excludes it by the progress clause rather than by the value of $\epsilon$. The excluded run is named with a criterion and a diagnostic rather than by judgement: 14\% of its frames, in one window of 26\,s, lie more than 0.4\,m from the path within 3.5\,m of the barrier face, against 0.400\,m everywhere else in the same run---a route divergence at one passage, where the reference crosses 1.2\,m from the flown line, and not a tracking error spread along the run. Including it would set $\epsilon=0.400$\,m, which is why the criterion ($\max>0.50$\,m) is stated with the diagnostic that justifies it. The 215{,}089 frames are also not that many independent trials: consecutive frames share a controller state, the envelope is observed on one airframe with one controller, and nothing here makes it a bound over $\mathcal{W}$."""

lines = paras(main)
i = find_line(lines, r"\emph{The stop term along the horizon.}", "p471")
lines[i] = P471
i = find_line(lines, "A witness that separates the two readings", "p473")
lines[i] = P473a
if lines[i + 1].strip() != "":
    sys.exit("expected blank after witness")
lines[i + 1] = "\n\n" + P473b
i = find_line(lines, "The quantifier is continuous", "p475")
lines[i] = P475
if lines[i + 1].strip() != "":
    sys.exit("expected blank after lipschitz")
lines[i + 1] = "\n\n" + PTUBE
main = "\n".join(lines)

# caption of Table IX
lines = paras(main)
ci = find_line(lines, "\\textsc{clear} & 1{,}049", "clear-row")
j = ci
while not lines[j].startswith("\\caption{"):
    j -= 1
    if j < 0:
        sys.exit("no caption")
lines[j] = r"""\caption{The stop term charged at every station of the authorized horizon, under three readings of the braking interval, at the worst-case body radius 0.4330\,m: all 1{,}084 logged queries of five runs, the margin being the least $\mathrm{d}_{\min}-r_{\mathrm{env}}-\text{braking}$ over all stations. The braking term is the scalar closure $c(\|v\|)$ (iso.), the along-velocity brake projected onto the surface being approached (proj.), or the sweep of the stop set the fallback reaches (set). The 27 \textsc{undecidable} queries issued no permit and are charged nowhere. A fourth reading, the closing speed toward the nearest surface, gives $+0.421$\,m for \textsc{clear} and $-$0.012\,m with one violation for \textsc{blocked}; it is not the contract's term, because it passes the two-surface case computed in the text.}"""
main = "\n".join(lines)

# ---------------------------------------------------------------- abstract tail
main = rep(main,
    r"""and executed inside a tube whose radius is charged in the distance term, measured on 215{,}089 frames of flight rather than inherited from the 6.6\,mm a stop settles to, since a check reading a different object than the one that moves is this paper's error one level down. The same misreading appears twice more: braking is charged as the closing speed toward the nearest surface, and the interval before a replacement exists is certified for every trajectory the fallback can produce under the disturbance set, not for the one it produced.""",
    r"""and executed inside a tube whose radius is charged together with the body, since the evidence must cover the ball of body plus deviation and not the centre's---measured on 215{,}089 frames of flight rather than inherited from the 6.6\,mm a stop settles to, and charged by its sign, which never leads the setpoint. The same misreading appears three more times: braking was charged as the closing speed toward the nearest surface, which passes a body facing a second surface inside its stop distance, so it is charged as the set the fallback can reach; the check on that set was a non-negative distance between two sets, which no pair of sets can fail, so it is a strict gap; and the containment term covered the body's centre, so it now covers the body. What the interval before a replacement exists is certified over is every trajectory the fallback can produce under the disturbance set, not the one it produced.""",
    "abstract")

# ---------------------------------------------------------------- limitation item 7
main = rep(main,
    r"""its tracking tube is measured on one airframe with one controller rather than proved, and the fallback's disturbance set is a residual margin on that tube rather than a certified reachable set---and the replacement branch""",
    r"""its tracking tube is measured on one airframe with one controller rather than proved, bounds the deviation from the path and not from the reference at the same instant, and rests on frames that are correlated rather than independent trials---and the fallback's disturbance set is a residual margin on that tube rather than a certified reachable set---and the replacement branch""",
    "limits")

MAIN.write_text(main, encoding="utf-8")
print("main.tex", len(main))

# ================================================================ add_contract.tex
cont = rep(cont,
    r"""\text{(A)}\ \ \mathsf{permit}(x_{t:t+H})\ \Rightarrow\ \mathcal{S}(x_{t:t+H})\subseteq\mathcal{F}_{\mathrm{cert}}(M)\\[1pt]
\qquad\qquad \wedge\ \forall\tau\in[t,t{+}H]:\ \mathrm{d}_{\min}(\mathcal{O},x_\tau)\ \ge\ r_{\mathrm{env}}+c(v_\perp)+m\\[1pt]""",
    r"""\text{(A)}\ \ \mathsf{permit}(x_{t:t+H})\ \Rightarrow\ \mathcal{S}(x_{t:t+H}\oplus\epsilon)\subseteq\mathcal{F}_{\mathrm{cert}}(M)\\[1pt]
\qquad\qquad \wedge\ \forall\tau\in[t,t{+}H]:\ \operatorname{gap}(x_\tau)>0\ \wedge\ \operatorname{gap}(\mathcal{R}_{\mathrm{stop}}(x_\tau))>0\\[1pt]""",
    "A")

cont = rep(cont,
    r"""\qquad\qquad\quad \wedge\ \forall\tau\in[t_p,t_p{+}H']:\ s_\tau\in\mathcal{R}(x'_\tau,\epsilon)\\[1pt]""",
    r"""\qquad\qquad\quad \wedge\ \forall\tau\in[t_p,t_p{+}H']:\ s_\tau\in\mathcal{R}^{-}(x'_\tau,\epsilon)\\[1pt]""",
    "B-prog")

cont = rep(cont,
    r"""\qquad\qquad\quad \mathrm{d}_{\min}(x'_\tau)\ge r_{\mathrm{env}}+\epsilon+c(v_\perp)+m\ \wedge\ x'_\tau\oplus\epsilon\subseteq\mathcal{F}_{\mathrm{cert}}(M)""",
    r"""\qquad\qquad\quad \operatorname{gap}(x'_\tau)>0\ \wedge\ \operatorname{gap}(\mathcal{R}_{\mathrm{stop}}(x'_\tau))>0\\[1pt]
\qquad\qquad\quad \wedge\ x'_\tau\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}\subseteq\mathcal{F}_{\mathrm{cert}}(M)""",
    "permit-tube")

cont = rep(cont,
    r"""One term is a reading rather than a symbol: $v_\perp=\max(0,-\mathbf{v}\!\cdot\!\hat{\mathbf{n}})$, with $\hat{\mathbf{n}}$ from the nearest surface point to the body centre, is the closing speed, so a body braking along a wall spends nothing of the wall's clearance and a body braking toward it spends all of it. The scalar $c(\|v\|)$ is sufficient and not necessary, and Sec.~\ref{sec:journal} charges both plus the sweep.""",
    r"""Three terms are definitions rather than symbols. $\operatorname{gap}(X)=\min_{p\in X}\mathrm{d}(p,\mathcal{O}_M)-r_{\mathrm{env}}-\epsilon$ is a signed clearance and not a distance: negative when the body envelope reaches a known occupied cell, zero when it touches one, so the clause asks for a strict positive sign, equivalently $X\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}\cap\mathcal{O}_M=\varnothing$, which is how the audit computes it. $\mathcal{R}_{\mathrm{stop}}(x_\tau)$ is the set the fallback sweeps from the station on the measured law $c(v)=0.47v+v^{2}/5.7$ along the velocity it carries, so the second clause compares space to space and the speed is a property of the query rather than of the horizon. $\mathcal{R}^{-}(x',\epsilon)=\mathcal{R}(x',\epsilon)\cap\{\operatorname{prog}\le\operatorname{prog}(x')\}$ is the tube truncated at the setpoint: the leading side is the one no tube bounds, and the lagging side is covered because (A) charges the stop from every station and the corridor ahead of the vehicle is certified. Two scalars remain as relaxations and not as the contract's term: $c(\|v\|)$, sufficient and not necessary, and its projection $c(\|v\|)\cos\theta$ onto the surface being approached. The closing speed toward the nearest surface, $c(v_\perp)$ with $\hat{\mathbf{n}}$ from the nearest surface point, is dropped: it passes a body that faces a second surface inside its stop distance, and it understates even the projection, since $c$ is convex with $c(0)=0$ and so $c(v\cos\theta)\le\cos\theta\,c(v)$ (Sec.~\ref{sec:journal}).""",
    "symbols")

cont = rep(cont,
    r"""so the test is one scalar per query, $\mathrm{d}_{\min}(\mathcal{S}(\xi_0)\oplus\delta,\mathcal{O}_M)\ge0$, and the record admits $\delta=0.232$\,m once the measured tracking tube is charged""",
    r"""so the test is one scalar per query, $\operatorname{gap}(\mathcal{S}(\xi_0)\oplus\delta)>0$---a strict gap, and not the non-negative distance the earlier form wrote, which no pair of sets can fail because intersecting sets have distance zero---and the record admits $\delta=0.232$\,m once the measured tracking tube is charged""",
    "gap-scalar")

cont = rep(cont,
    r"""It is measured: over 215{,}089 frames of gated cruise in 73 runs, the largest distance between the flown position and the commanded polyline is 0.208\,m, the median 0.134\,m, and one run is excluded because its executed route lies 1.2\,m off the commanded one---a registration error of the log, not a tracking error of the controller.""",
    r"""It is measured, in two quantities that are not interchangeable. Over 215{,}089 frames of gated cruise in 73 runs, the largest distance between the flown position and the commanded path is 0.208\,m (median 0.134\,m); at the same frame the distance between the flown position and the reference it was tracking reaches 1.187\,m (median 0.495\,m). The first bounds how far the body leaves the corridor, the second is what a time-indexed tube would need, and a 5\,m lag on a straight line has zero of the first and 5\,m of the second, so the smaller number cannot stand for the larger. What makes $\epsilon=0.208$ serviceable here is the sign: progress along the reference never runs ahead of it (largest $-$0.045\,m, largest lag 2.341\,m, never past the end of the path by $-$0.288\,m), so the execution sits behind its setpoint on a station the certificate covers, and $\mathcal{R}^{-}$ carries that as a clause. One run is excluded on a criterion and with a diagnostic rather than by judgement: 14\% of its frames, in one window of 26\,s, lie more than 0.4\,m from the path within 3.5\,m of the barrier face, against 0.400\,m everywhere else in the same run---a route divergence at one passage, where the reference crosses 1.2\,m from the flown line, not a tracking error of the controller. Including it would set $\epsilon=0.400$\,m.""",
    "tube")

cont = rep(cont,
    r"""the narrowest margin is 0.401\,m at the worst-case body radius and 0.421\,m once the braking is charged only as closing speed, and no authorization passes at its endpoint while failing inside---so the stronger form was adopted at no cost here. What it is for is a permit revoked in the middle of a fast approach, and the witness there passes at its endpoint with 0.267\,m of margin while sitting 0.245\,m inside the wall at the fillet.""",
    r"""the narrowest margin is 0.401\,m at the worst-case body radius, 0.418\,m once the braking is charged as the projected brake and 0.440\,m as the sweep, and no authorization passes at its endpoint while failing inside---so the stronger form was adopted at no cost here. What it is for is a permit revoked in the middle of a fast approach, and the witness there passes at its endpoint with 0.267\,m of margin while sitting 0.2404\,m inside the wall at the fillet dead on, 0.2455\,m as a swept body.""",
    "witness-margin")

CONT.write_text(cont, encoding="utf-8")
print("add_contract.tex", len(cont))
