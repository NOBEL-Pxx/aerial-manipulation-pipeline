from pathlib import Path

p = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\add_contract.tex")
t = p.read_text(encoding="utf-8")
assert t.count(r"\operatorname{cl}(\mathcal{B}_{\mathrm{stop}}") == 2, t.count(r"\operatorname{cl}(\mathcal{B}_{\mathrm{stop}}")

a1 = (r"\qquad \wedge\ \forall\tau\in[t,t{+}H]:\ "
      r"\operatorname{cl}(\mathcal{B}_{\mathrm{stop}}(x_\tau);0)>0\\[1pt]")
n1 = (r"\qquad \wedge\ \forall\tau\in[t,t{+}H]:\ "
      r"\mathcal{B}_{\mathrm{stop}}(x_\tau)\subseteq\mathcal{F}_{\mathrm{cert}}(M)\\[1pt]")
assert t.count(a1) == 1
t = t.replace(a1, n1)

a2 = r"\qquad\quad \wedge\ \operatorname{cl}(\mathcal{B}_{\mathrm{stop}}(x'_\tau);0)>0\\[1pt]"
n2 = r"\qquad\quad \wedge\ \mathcal{B}_{\mathrm{stop}}(x'_\tau)\subseteq\mathcal{F}_{\mathrm{cert}}(M)\\[1pt]"
assert t.count(a2) == 1
t = t.replace(a2, n2)

a3 = (r"\qquad\quad \mathcal{S}(\xi_{t:t+\Delta})\cap\mathcal{O}=\varnothing\ \wedge\ "
      r"\xi_{t+\Delta}\in\mathcal{T}\ \wedge\ \forall k>\Delta:\ \xi_{t+k}\in\mathcal{T}\\[1pt]")
n3 = (r"\qquad\quad \mathcal{S}(\xi_{t:t+\Delta})\subseteq\mathcal{F}_{\mathrm{cert}}(M)\ \wedge\ "
      r"t{+}\Delta-t_{\mathrm{obs}}\ \le\ T_{\mathrm{eff}}\\[1pt]" "\n"
      r"\qquad\quad \wedge\ \xi_{t+\Delta}\in\mathcal{T}\ \wedge\ \forall k>\Delta:\ \xi_{t+k}\in\mathcal{T}\\[1pt]")
assert t.count(a3) == 1
t = t.replace(a3, n3)

anchor = "The branch structure of (B) is the half a refusal slips through"
assert t.count(anchor) == 1

para = (
r"\emph{The stop clause is stated as containment, because the clearance form is satisfied by a map that has not looked.} "
r"Written as $\operatorname{cl}(\mathcal{B}_{\mathrm{stop}};0)>0$, the clause asks only that the swept stopping body not touch a cell "
r"already labelled occupied. On the five gated runs 30{,}996 frames carry a certificate, and on none of them does an occupied cell lie "
r"inside the frame's stop sweep: the clearance form passes on every frame and refuses none of them, so as a test it constrains nothing---"
r"the silence a map with $\mathcal{O}=\varnothing$ produces. Read as evidence, the sweep must sit inside "
r"$\mathcal{F}_{\mathrm{cert}}(M)$ of the snapshot the certificate names. That reading accepts 29{,}926 of the 30{,}996 frames and "
r"refuses the other 1{,}070, which are the 1{,}070 the monitor's stop clause counts; at the body radius it separates 30{,}930 from "
r"30{,}996, a gap of 66. The 33 refusals whose stopping sweep crosses unknown rather than occupied are the states the two readings "
r"disagree about: under the clearance form they are certified, under the evidence form they are not. The formula now uses the reading "
r"the experiment already used. $\mathsf{CertifiedStop}$ carries the age bound as well, because a stop certified on a snapshot older "
r"than $T_{\mathrm{eff}}$ is the object the horizon clause rejects, taken one branch over." "\n\n"
)

t = t.replace(anchor, para + anchor)
p.write_text(t, encoding="utf-8")
print("ok", len(t))
