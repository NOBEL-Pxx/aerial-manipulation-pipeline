import pathlib

ROOT = pathlib.Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115')


def sub(path, old, new, n=1):
    s = path.read_text(encoding='utf-8')
    assert s.count(old) == n, (path.name, s.count(old), old[:70])
    path.write_text(s.replace(old, new), encoding='utf-8')
    print('ok', path.name, old[:50])


MAIN = ROOT / 'main.tex'
CON = ROOT / 'add_contract.tex'

# ---- 478: one gap operator -> one operator with the slack at the call site
sub(MAIN,
    r"""The same substitution applies to the tube: the distance term is the same gap, and $X\oplus\epsilon\subseteq\mathcal{F}_{\mathrm{cert}}$ becomes $X\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}\subseteq\mathcal{F}_{\mathrm{cert}}$, because the body is not a point and $\epsilon$ is not the body.""",
    r"""The substitution applies to the tube as well, and it has to be made on the right object: $X\oplus\epsilon\subseteq\mathcal{F}_{\mathrm{cert}}$ becomes $X\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}\subseteq\mathcal{F}_{\mathrm{cert}}$, because the body is not a point and $\epsilon$ is not the body, and the clearance is $\operatorname{cl}(X;r)=\min_{p\in X}\mathrm{d}(p,\mathcal{O}_M)-r$ with the slack named at the call site---$r=r_{\mathrm{env}}+\epsilon$ on the centre path, $r=0$ on $\mathcal{R}_{\mathrm{stop}}\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}$, which already contains the body. Applied with one slack to both, the operator charges the body twice: a stop whose swept body sits 0.50\,m from a surface scores $-0.141$\,m. The refusal is conservative and the margin is not a distance, which is why the two call sites are now distinguished.""")

# ---- 531: limitations, tracking item
sub(MAIN,
    r"""its tracking tube is measured on one airframe with one controller rather than proved, bounds the deviation from the path and not from the reference at the same instant, and rests on frames that are correlated rather than independent trials""",
    r"""its tracking tube is measured on one airframe with one controller rather than proved, bounds the deviation from the path and not from the reference at the same instant, and rests on frames that are correlated rather than independent trials; the executed-region audit closes the gap between that tube and the body it is charged on and finds it open---943 frames of 30{,}636 at 0.208\,m, at 43 certificates, none a contact---so the monitor that would close it is specified here and not flown, and neither is the re-flight of the 37 refusals that would price them in contact and completion rather than in cells""")

# ---- abstract: the sign argument -> the frame-level result
sub(MAIN,
    r"""and charged by its sign, which never leads the setpoint.""",
    r"""and checked against the certificate in force at every frame rather than at the query, where the flown body leaves it on 943 of 30{,}636 frames.""")

# ---- contract line 36: the quantified stop branch
sub(CON,
    r"""What the stop experiments of Sec.~\ref{sec:validity} supply is the ``$\exists\Delta\le\Delta_{\max}$'' of (B) for one controller on one platform, not yet the ``$\forall s_0$''.""",
    r"""What the stop experiments of Sec.~\ref{sec:validity} supply is the ``$\exists\Delta\le\Delta_{\max}$'' of (B) for one controller on one platform, on the member of $\mathrm{Traj}(\pi_{\mathrm{fb}},\mathcal{X}_t,\mathcal{W})$ that was flown---and \textsc{CertifiedStop} now carries that set, $\forall\xi$, for the same reason \textsc{CertTransition} does: a branch that guarantees the realized path and not the set is safe in still air and drifts in a crosswind, and the drift measured here is 0.20\,m. The predicate is therefore written with the quantifier its guarantee needs and discharged on one member of it, which is the weaker claim and is stated as such---one recorded stopping controller, fifteen of fifteen cells inside a window fixed before the run, not a robust stop over $\mathcal{W}$.""")

print('done')
