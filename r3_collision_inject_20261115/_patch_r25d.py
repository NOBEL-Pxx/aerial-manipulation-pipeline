import pathlib
ROOT = pathlib.Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115')


def sub(name, old, new, n=1):
    p = ROOT / name
    s = p.read_text(encoding='utf-8')
    assert s.count(old) == n, (name, s.count(old), old[:60])
    p.write_text(s.replace(old, new), encoding='utf-8')
    print('ok', name, old[:40])


sub('main.tex',
    r"""equivalently $\operatorname{gap}(\mathcal{S}(\xi_0)\oplus\delta)>0$ with $\operatorname{gap}(X)=\min_{p\in X}\mathrm{d}(p,\mathcal{O}_M)-r_{\mathrm{env}}-\epsilon$ and a strict sign, so that contact reads as a refusal.""",
    r"""equivalently $\operatorname{cl}(\mathcal{S}(\xi_0)\oplus\mathcal{B}_\delta;0)>0$ with the strict sign, so that contact reads as a refusal; the slack is zero there because $\mathcal{S}$ already contains the body.""")

sub('add_contract.tex',
    r"""so the test is one scalar per query, $\operatorname{gap}(\mathcal{S}(\xi_0)\oplus\delta)>0$---a strict gap,""",
    r"""so the test is one scalar per query, $\operatorname{cl}(\mathcal{S}(\xi_0)\oplus\mathcal{B}_\delta;0)>0$---a strict clearance on a set that already contains the body,""")
print('done')
