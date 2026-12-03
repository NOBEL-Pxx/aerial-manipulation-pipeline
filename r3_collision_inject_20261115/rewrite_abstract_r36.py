from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\main.tex")
text = p.read_text(encoding="utf-8")
start = text.index(r"\emph{Fallback.}")
end = text.index(r"\emph{Timing.}")
new = r"""\emph{Fallback.} The historical 4-of-37 stopping-opportunity count is not a known-free certificate. The exact predicate under the strict unknown-veto policy refuses the visible mission at segment 306 while lifting at 0.390\,m/s, 24.98\,m from the barrier, with zero progress; the 15\,s test ends with no contact, but all 900 stop intervals lie outside known-free coverage (seven cubes at 0.433\,m, fourteen at 0.641\,m, nearest face 68.4\,mm), so the stop passes Definition~2 and is not a $\mathsf{CertifiedStop}$. The predicted brake line differs in time as well as space: at the refusal state it is 0.2088\,m against 0.08466\,m executed, ending 0.2074\,m beyond, yet the executed path stays within $4.49\times10^{-5}$\,m of the line and both touch seven cubes; the old 0.3634\,m separation is 0.1560\,m of lookahead displacement plus this 0.2074\,m overshoot, not a braking-model error. At the 0.4\,s horizon the query pose is 0.1006\,m above the state actually reached and checks five cubes where that state's stop touches eight. A $2\times2$ at the same state separates geometry from policy: both centre and exact certify when unknown cells are admitted and both refuse when they are vetoed; the partial arms fly 24.125 and 24.525\,m and stop with 900/900 covered intervals, the strict arms stop at once with 0/900. Across the 1{,}049 clear queries strict centre certifies 82 and strict exact 885; all 803 geometry disagreements are centre refusal and exact clearance, none the reverse. The earlier \textsc{clear}$\to$\textsc{unknown} pair is therefore a policy effect, and exact geometry is the less conservative one. A 0.25\,m shell removes 96.3\% of each unknown cube's volume: 396 of the 954 refusals become non-refusals under that relaxation, without new evidence. The first decision follows a 6.64\,m climb, with no \textsc{clear} before it; $\mathrm{Permit}=0$ and $\mathsf{CertifiedFallback}=0$.

"""
text = text[:start] + new + text[end:]
p.write_text(text, encoding="utf-8", newline="\n")
print("abstract fallback words", len(new.split()))
