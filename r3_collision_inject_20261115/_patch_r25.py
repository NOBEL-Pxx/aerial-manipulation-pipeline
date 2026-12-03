import pathlib, sys

MAIN = pathlib.Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex')
TXT = MAIN.read_text(encoding='utf-8')


def one(prefix, s=None):
    s = s or TXT
    hits = [i for i, ln in enumerate(s.split('\n')) if ln.startswith(prefix)]
    assert len(hits) == 1, (prefix[:60], len(hits))
    return hits[0]


lines = TXT.split('\n')

# ---------------------------------------------------------------- paragraph 482
OLD_PREFIX = '\\emph{What the tube is charged on, and how far along the path it is charged.}'
i = one(OLD_PREFIX)
assert lines[i].rstrip().endswith('a bound over $\\mathcal{W}$.') or True
assert 'makes it a bound over' in lines[i]

NEW_PAR = r"""\emph{What the tube is charged on, how far along the path, and whether the body that flies it stays inside.} The radius enters three terms and the record prices all three at five values (Table~\ref{tab:radius}). In containment it is charged with the body, and that is what the 37 of Sec.~\ref{sec:contract} is: of the 1{,}049 permitted authorizations, 0, 5, 37, 244 and 920 lose known-free coverage of the body ball at $\epsilon=0$, 15\,mm, 0.208, 0.400 and 1.200\,m, and only at the last does the ball reach an occupied cell (3 queries) or the stop sweep do so (5). The 37 is therefore a property of the radius and not of the gate, and the radius is a decision (Sec.~\ref{sec:validity}) whose price is now on the table rather than in a footnote. The radius is measured, in two quantities that are not interchangeable. Over 215{,}089 frames of gated cruise in 73 runs the largest distance from the flown position to the commanded path is 0.208\,m, median 0.134\,m; at the same frame the distance from the flown position to the reference it was tracking reaches 1.187\,m, median 0.495\,m, 5.7 times the path figure. The first bounds how far the body leaves the corridor; the second is what a tube drawn about the setpoint would need; a 5\,m lag on a straight line has zero of the first and 5\,m of the second, so the smaller number bounds nothing about the larger.
\emph{The clause that this falsifies, and the one that replaces it.} The previous version reconciled the two by truncating the tube at the setpoint, $\mathcal{R}^-(x',\epsilon)=\mathcal{R}(x',\epsilon)\cap\{\operatorname{prog}\le\operatorname{prog}(x')\}$, on the argument that the execution only ever lags. Truncation removes cells: it cannot stretch a ball of radius 0.208\,m to a state measured 1.187\,m from its centre, so under that clause the largest measured reference error satisfies $s_\tau\notin\mathcal{R}^-(x'_\tau,0.208)$, and the clause is refuted by the record it was written to explain. Nor does the observation it rested on survive as an invariant---progress never ahead of the reference, largest $-$0.045\,m and largest lag 2.341\,m, is a fact about 73 flights, and one gust or one reset ends it. The clause is therefore stated on the body and not on the setpoint, $\forall\tau\in[t_p,t_p{+}H']:\mathcal{E}(\tau)\subseteq\mathcal{F}_{\mathrm{cert}}(M)$ with $\mathcal{E}(\tau)=s_\tau\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}$, and it is evaluated at every frame against the certificate in force---the last one issued, on the map snapshot the gate saw---and not only at the query that issued it. The audit answers no. At $\epsilon=0$ the flown body lies inside its certificate on all 30{,}636 frames of five gated runs, which is the control that says the frame-to-certificate binding is right; at 0.208\,m it leaves it on 943 frames and at 43 of the 1{,}293 certificates, at 0.400\,m on 1{,}655 and 77, at 1.200\,m on 28{,}558 and 1{,}191; no frame at any radius puts the body ball on an occupied cell. The failure is structural, and it is this paper's theme a third time: a permit is a tube forward of the query station, the body lags up to 2.341\,m behind that station, and the lagging part of the body sits behind the certificate's own start, where the clause charged nothing. Extending the certificate backward by the measured lag would put it over a map snapshot the vehicle has already left; the repair is a monitor, one containment test per frame with escalation to a re-query, and 943 frames is its firing rate here---43 certificates, none of them a contact.
\emph{A refusal is evidence, and what it costs to act on.} The 37 are not 37 near-misses: they are 37 places where the evidence the body needed was never asked for, and the difference is measured at the instant of refusal. From the recorded state, along the recorded velocity, over the fitted brake, does a certified stop exist? At $\epsilon=0.208$\,m, 4 of the 37 have one, 33 do not---their braking distance already reaches cells that are unknown and not occupied---and none is already inside an occupied cell. So for 33 of the 37 the correct refusal cannot be discharged where it is issued: the gate was right, and the certificate still arrived too late to brake inside space it had evidence for. That is the horizon failure of the contract in the contract's own numbers, and it is cheap to state against the cost of fixing it: the fix is a lookahead that arrives before the stop distance is spent, which this gate has not flown.
\emph{The excluded run, judged by its log rather than by its criterion.} One flight in 74 is excluded, on a maximum deviation above 0.50\,m, and the diagnostic that used to justify the criterion does not survive re-measurement: the offsets are not rigid, and the residual about their mean reaches 1.129\,m. What the log does carry is a ceiling. Across the window's 1{,}550 frames the distance from the flown point to the reference polyline climbs from 0.402\,m to 1.200\,m and stays there---56\% of the frames sit at exactly 1.2000\,m, the rest between 0.402 and 1.1999\,m, the window's standard deviation 0.218\,m---and the onset carries no reference discontinuity, the largest reference step being 0.002\,m against a median of 0.008\,m. One rigid translation, 0.209\,m in $x$ and 0.939\,m in $y$, brings the whole passage within 0.357\,m of the reference; outside the window the same flight tracks the same reference at 0.3999\,m, median 0.124. A deviation that pins itself at exactly 1.2000\,m is generated rather than flown---a clamp on the reference track or a lane offset in the commanded route---and this log does not separate the two, which is what is claimed and not more. The departure is also confined to one passage of 26\,s within 3.5\,m of the barrier face, which is exactly where a deviation matters, which is why the exclusion is priced instead of merely preferred: 0.400\,m is what the run's remaining 9{,}250 frames reach and 1.200\,m what the window reaches, so the earlier text's ``14\% of frames above 0.400\,m'' and its ``$\epsilon=0.400$\,m if the run is included'' named different supports and are now named. Including the run multiplies the containment cost by 6.6, 244 against 37, and that number is on the table because it is what a reader needs in order to judge the exclusion. What those frames are not is independent trials: consecutive frames share a controller state, the envelope is one airframe with one controller, and nothing here makes it a bound over $\mathcal{W}$."""

TABLE = r"""\begin{table}[t]
\centering
\renewcommand{\arraystretch}{0.64}
\caption{One radius, five answers. Cover: permitted authorizations, of 1{,}049, that lose known-free coverage of the body ball; ball and sweep: those whose ball, or whose stop sweep, reaches an occupied cell. Out and certs: frames, of 30{,}636 in five gated runs, on which the flown body leaves the certificate in force, and certificates affected, of 1{,}293. Stop: withdrawals that admit a certified stop at the instant they are issued.}
\label{tab:radius}
\footnotesize
\setlength{\tabcolsep}{3pt}
\begin{tabular}{@{}lcccccc@{}}
\toprule
& \multicolumn{3}{c}{of 1{,}049 permits} & \multicolumn{2}{c}{of 30{,}636 frames} & \\
\cmidrule(lr){2-4}\cmidrule(lr){5-6}
$\epsilon$ (m) & cover & ball & sweep & out & certs & stop \\
\midrule
0      & 0   & 0 & 0 & 0        & 0     & --- \\
0.015  & 5   & 0 & 0 & 17       & 2     & 0/5 \\
0.208  & 37  & 0 & 0 & 943      & 43    & 4/37 \\
0.400  & 244 & 0 & 0 & 1{,}655  & 77    & 193/244 \\
1.200  & 920 & 3 & 5 & 28{,}558 & 1{,}191 & 0/920 \\
\bottomrule
\end{tabular}
\end{table}
"""

lines[i] = NEW_PAR
lines.insert(i, TABLE + '')

TXT = '\n'.join(lines)
MAIN.write_text(TXT, encoding='utf-8')
print('paragraph 482 replaced, table inserted')
