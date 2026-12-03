import pathlib
P = pathlib.Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\add_contract.tex')
s = P.read_text(encoding='utf-8')

old_a = r"""\qquad\qquad \wedge\ \forall\tau\in[t,t{+}H]:\ \operatorname{cl}(x_\tau;r_{\mathrm{env}}{+}\epsilon)>0\ \wedge\ \operatorname{cl}(\mathcal{B}_{\mathrm{stop}}(x_\tau);0)>0\\[1pt]"""
new_a = r"""\qquad\qquad \wedge\ \forall\tau\in[t,t{+}H]:\ \operatorname{cl}(x_\tau;r_{\mathrm{env}}{+}\epsilon)>0\\[1pt]
\qquad\qquad \wedge\ \forall\tau\in[t,t{+}H]:\ \operatorname{cl}(\mathcal{B}_{\mathrm{stop}}(x_\tau);0)>0\\[1pt]"""
assert s.count(old_a) == 1
s = s.replace(old_a, new_a)

old_b = r"""\qquad\qquad\quad \operatorname{cl}(x'_\tau;r_{\mathrm{env}}{+}\epsilon)>0\ \wedge\ \operatorname{cl}(\mathcal{B}_{\mathrm{stop}}(x'_\tau);0)>0\\[1pt]"""
new_b = r"""\qquad\qquad\quad \operatorname{cl}(x'_\tau;r_{\mathrm{env}}{+}\epsilon)>0\\[1pt]
\qquad\qquad\quad \wedge\ \operatorname{cl}(\mathcal{B}_{\mathrm{stop}}(x'_\tau);0)>0\\[1pt]"""
assert s.count(old_b) == 1
s = s.replace(old_b, new_b)
P.write_text(s, encoding='utf-8')
print('split')
