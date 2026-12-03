import io, pathlib, sys

p = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
text = p.read_text(encoding="utf-8")

start_marker = r"\emph{The exact predicate in the loop, not on the audit bench.}"
end_marker = r"\emph{Denial does not imply a certified fallback.}"
start = text.index(start_marker)
end = text.index(end_marker)

new = r"""\emph{The exact predicate in the loop, not on the audit bench.} The row is not a replay: \texttt{stop\_certificate} now calls the closed capsule--AABB predicate when \texttt{WM\_EXACT\_VOLUME} is set, replacing the $3\times3\times3$ centre block. On the visible scene the exact gate refuses at segment 306, at $[0.000,-0.000,7.943]$ and 0.390\,m/s while the vehicle is still lifting; the horizontal goal is 150.5\,m away, the barrier 24.98\,m, and the executed 15\,s stop ends at 0.013\,mm/s with 1.47\,mm anchor error and 39.0\,mm drift, no contact. The gate issues no \textsc{clear} before that refusal, so this is a first-decision rejection, not a late revocation. The first logged frame is $t=3.850$\,s at $z=1.300$\,m; the refusal is $t=8.933$\,s at $z=7.943$\,m, so the body climbs 6.643\,m before the gate's first decision. \emph{The scope of this gate is mission legs, not takeoff}: $\mathrm{SafetyScope}=\mathrm{MissionLegs}$, the climb is commanded outside the contract, no independent takeoff guard is claimed, and including it would require the takeoff sweep itself to be inside $\mathcal{F}_{\mathrm{cert}}(M)$ or an external controlled zone. The 15\,s stop passes Definition~2 but is not a $\mathsf{CertifiedStop}$: with the map frozen at the refusal, the exact cube audit tests all 900 intervals of the executed 901-frame stop and finds every one outside known-free coverage---seven unlabelled cubes at $0.433$\,m, fourteen at $0.641$\,m, nearest face $68.437$\,mm. No occupied cube is intersected. A no-contact stop is thus evidence-uncovered and cannot be upgraded by the contact probe.

\emph{The predicted and executed sweeps are not the same object.} Anchoring both at the refusal state removes the temporal confound. The immediate brake line runs $0.208848$\,m from $z=7.943437$ to $8.152285$; the executed fixed-anchor stop runs $0.084656$\,m, rises $0.001466$\,m and ends at $[0.000003,-0.000004,7.944902]$. They end $0.207382$\,m apart, but the executed path stays at most $4.488\times10^{-5}$\,m from the predicted line, with a final deviation of $9.68\times10^{-8}$\,m, and both sweeps touch seven unknown cubes at $0.433$\,m (intersection seven, both set differences empty). At $0.641$\,m the aligned prediction touches eighteen and the execution fourteen, all fourteen common, with four prediction-only cubes in the $z=9.0$ layer. The $0.3634$\,m endpoint separation reported in the previous version decomposes exactly into the $0.156022$\,m lookahead displacement and the $0.207382$\,m brake-line overshoot: it is not a braking-model error.

The $0.4$\,s lookahead asks a different question, and it does not preserve the state. The queried pose is $[-0.000001,-0.000004,8.099459]$; the state actually reached 0.4\,s later is $[0.003794,-0.013714,7.999900]$. The query is $0.100570$\,m above it, because the controller saturates at $z=8.0$\,m: along the velocity the body advances $0.056464$\,m rather than the $0.156022$\,m assumed by $vL$, with $0.014225$\,m of lateral motion. On the frozen map the lookahead predicate therefore touches five unknown cubes while the stop predicted from the actual future state touches eight; the intersection is five and the three future-only cubes are $(-0.75,0,7.5)$, $(0,0.75,7.5)$ and $(0.75,0,7.5)$. At $0.641$\,m the counts are 22 and 18, intersection 18, with four lookahead-only cubes at $z=9.0$. A lookahead query can miss lower evidence not because the brake model is wrong but because the query state is above the state the vehicle can actually occupy.

\emph{Set inclusion is not swept-volume inclusion.} The $14\subseteq22$ relation at $0.641$\,m is true of the unknown \emph{voxel} sets touched by the two sweeps, and nothing stronger. Sampling both swept volumes at 60\,Hz gives a one-sided supremum of $0.156022$\,m from the executed set to the predicted set and $0.321835$\,m in reverse; the sampled Hausdorff distance is $0.321835$\,m and continuous containment of the execution is false. A 60\,Hz sample is a lower bound on the continuous supremum, so a positive value already refutes the containment claim. Only the same-anchor comparison supports alignment, with a supremum of $4.488\times10^{-5}$\,m and seven cubes on both sides. The discrete cube set and the continuous body sweep are different objects; containing one does not contain the other.

\emph{A $2\times2$ separates geometry from evidence policy.} The earlier pair compared the deployed two-tier centre gate, which admits unknown cells as unverified, with the exact capsule--AABB gate, which vetoes them. Two factors changed together. We therefore evaluate four cells at the same first state, on the same frozen map ($4{,}890$ known-free, $532$ occupied, cell $0.75$\,m), with the same query parameters (radius $0.433$\,m, latency $0.467$\,s, deceleration $2.85$\,m/s$^2$, lookahead $0.4$\,s): centre block or exact volume, crossed with a partial policy that vetoes only occupied cells or a strict policy that vetoes unknown and occupied cells. The partial arm is not the deployed corridor rule: it admits every unknown cell, an $\epsilon$-infinite reading chosen to hold the policy dimension fixed, and it cannot be read as the deployed gate's performance.

At this state both geometries return the same binary verdict under each policy (Table~\ref{tab:factorial}). Under partial evidence both certify, with 264 unknown cells in the centre block and 5 in the exact volume; under strict evidence both refuse, with the same 264 and 5. Geometry changes the amount and location of offending evidence, not the verdict; the policy alone changes both predicates from permitted to refused. That is the identification the previous pair lacked, and it points the other way: the exact predicate sees fewer unknown cells because it tests the body volume rather than the $3\times3\times3$ centre block, so at fixed policy it is the \emph{less} conservative geometry.

The same asymmetry holds over the recorded population. Recomputing all 1{,}049 queries that the five runs had permitted gives 82 certified and 967 refused for strict centre, 885 certified and 164 refused for strict exact; both partial policies certify all 1{,}049. There are 803 geometry disagreements under strict evidence and none under partial, and all 803 are centre refusal with exact clearance; not one is exact refusal with centre clearance. The older strict centre-block arm also refuses at segment 306, as the previous version noted. The \textsc{clear}$\to$\textsc{unknown} change in the paired flight is therefore an evidence-policy effect, not an exact-geometry effect.

The physical arms separate what the verdicts cannot. Both partial arms clear, fly and then stop: centre 24.125\,m with $1.089$\,m minimum centre clearance, exact 24.525\,m with $0.704$\,m, neither contacting, both passing the 15\,s stop with 900/900 intervals inside known-free coverage. Both strict arms refuse at the first state and stop at once: zero progress, no contact, the same 15\,s stop with $1.3\times10^{-5}$\,m/s terminal speed and $1.466$\,mm anchor error, but 0/900 intervals inside known-free coverage and 6{,}300 unknown cell-frames (seven cubes over 900 frames). Their $24.980$\,m clearance is the initial distance to the barrier, not a distance achieved by motion. The policy determines whether the vehicle flies or stops; the geometry determines how far the moving arm gets and how close it comes (the exact partial arm flies $0.400$\,m farther and stops $0.385$\,m closer). The strict policy does not buy evidence coverage: it ends in a stop that is uncovered for every interval, while the partial stop is covered for every interval. The sentence in the previous version that the exact rule spends progress ``to buy evidence coverage'' is withdrawn.

\begin{figure*}[t]
\centering
\includegraphics[width=\textwidth]{fig11_gate_decomposition.pdf}
\caption{The gate decomposed at one refusal state. (a) The $2\times2$ of geometry and unknown-cell policy on the frozen map, with the certified count over the 1{,}049 recorded clear queries and the executed outcome of each arm. (b) Horizontal paths of the two partial arms from the shared start; both strict arms stop at the origin. (c) Predicted brake line from the refusal state (green), from the $0.4$\,s lookahead pose (blue), and the executed stop (black). The lookahead query is $0.1006$\,m above the state actually reached at that time and checks a different, higher set of cubes.}
\label{fig:mechanism}
\end{figure*}

\begin{table}[t]
\centering
\renewcommand{\arraystretch}{0.66}
\caption{The $2\times2$ at the first visible decision state, with the same scene, seed, map, pose and controller. ``Cert.'' counts certified queries among the 1{,}049 recorded clear queries; those queries come from five earlier runs, not from these four arms. ``Stop audit'' is the 15\,s Definition~2 test followed by the number of stop intervals inside known-free coverage. Partial evidence here admits all unknown cells and vetoes only occupied cells; it is a controlled reading, not the deployed corridor rule. The deployed centre flight of 24.599\,m is excluded from this symmetric vector because its barrier halt has no 15\,s acceptance.}
\label{tab:factorial}
\scriptsize
\setlength{\tabcolsep}{2.4pt}
\begin{tabular}{@{}lcccccc@{}}
\toprule
Geometry / policy & verdict & cert. & progress (m) & min clear. (m) & contacts & stop audit \\
\midrule
centre / partial & \textsc{clear} & 1{,}049 & 24.125 & 1.089 & 0 & pass; 900/900 \\
exact / partial & \textsc{clear} & 1{,}049 & 24.525 & 0.704 & 0 & pass; 900/900 \\
centre / strict & \textsc{unknown} & 82 & 0.000 & 24.980 & 0 & pass; 0/900 \\
exact / strict & \textsc{unknown} & 885 & 0.000 & 24.980 & 0 & pass; 0/900 \\
\bottomrule
\end{tabular}
\end{table}

"""

text = text[:start] + new + text[end:]
p.write_text(text, encoding="utf-8", newline="\n")
print("rewrote V-H block, chars", len(new))
