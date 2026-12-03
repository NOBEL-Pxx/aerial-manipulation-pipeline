import pathlib
ROOT = pathlib.Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115')


def sub(name, old, new, n=1):
    p = ROOT / name
    s = p.read_text(encoding='utf-8')
    assert s.count(old) == n, (name, s.count(old), old[:60])
    p.write_text(s.replace(old, new), encoding='utf-8')
    print('ok', name, old[:40])


sub('add_contract.tex',
    r"""\operatorname{cl}(x_\tau;r_{\mathrm{env}}{+}\epsilon)>0\ \wedge\ \operatorname{cl}\bigl(\mathcal{R}_{\mathrm{stop}}(x_\tau)\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon};0\bigr)>0""",
    r"""\operatorname{cl}(x_\tau;r_{\mathrm{env}}{+}\epsilon)>0\ \wedge\ \operatorname{cl}(\mathcal{B}_{\mathrm{stop}}(x_\tau);0)>0""")

sub('add_contract.tex',
    r"""\operatorname{cl}(x'_\tau;r_{\mathrm{env}}{+}\epsilon)>0\ \wedge\ \operatorname{cl}\bigl(\mathcal{R}_{\mathrm{stop}}(x'_\tau)\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon};0\bigr)>0""",
    r"""\operatorname{cl}(x'_\tau;r_{\mathrm{env}}{+}\epsilon)>0\ \wedge\ \operatorname{cl}(\mathcal{B}_{\mathrm{stop}}(x'_\tau);0)>0""")

sub('add_contract.tex',
    r"""$r=0$ on $\mathcal{R}_{\mathrm{stop}}(x)\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}$, which already is one.""",
    r"""$r=0$ on $\mathcal{B}_{\mathrm{stop}}(x)=\mathcal{R}_{\mathrm{stop}}(x)\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}$, which already is one.""")

sub('main.tex',
    r"""$r=0$ on $\mathcal{R}_{\mathrm{stop}}\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}$, which already contains the body.""",
    r"""$r=0$ on $\mathcal{B}_{\mathrm{stop}}=\mathcal{R}_{\mathrm{stop}}\oplus\mathcal{B}_{r_{\mathrm{env}}+\epsilon}$, which already contains the body.""")
print('done')
