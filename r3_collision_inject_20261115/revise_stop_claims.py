"""Exact, checked edits for the audited stop-window correction."""
from pathlib import Path
p=Path(__file__).resolve().parent/'main.tex'
s=p.read_text(encoding='utf-8')
edits={
    r'$\eta(\bot_D)=\textsf{forbid}$ repairs absence':
    r'$\eta(d)=\textsf{forbid}$ for all $d<\textsf{permit}$ repairs absence',
    'so the rule certifies the centre path, not the swept body: Def.~1 containment is met on the corridor, not the ring.':
    'so the rule checks sampled centre cells, not a continuously certified path or swept body. Rounding samples to voxel centres is not a supercover traversal; neither between-sample containment nor Def.~1 containment is established.',
    r'Re-flown with everything else fixed the same rule stops: the refusal brakes 0.46 to 0.18\,m/s in 0.5\,s, then creeps at 0.22\,m/s, so the 3\,s timer, not a braking model, sets the margin---0.30\,m of centre clearance, 4.9\,cm of skin, no contact frame. The re-flight ships as a per-step dump: 3{,}486 frames, 165 map deltas, 141 decisions.':
    r'Re-execution exposes a reporting-window failure. The saved task trajectory has 3{,}486 positions, 165 map deltas and 141 decisions, and ends at global frame 3716 with 0.299\,m centre clearance and 0.225\,m/s speed. Physics continues for 300 settling steps omitted from that trajectory. Contact starts at frame 3732, 0.267\,s after task halt: the full run has 272 contact poll frames and minimum centre clearance 0.250\,m. An instrumented repeat reproduces these values exactly; the oracle intervention changes authorisation but does not produce a collision-free completed stop. Paired waits of 2.7/3.0/3.3\,s produce respectively 0/0/2 task contact frames and 83/272/287 full-run contact frames. Raising the forward reference speed by 10\% produces 274 full-run contact frames. These are one-seed sensitivities, not safety guarantees; the 0.2\,s command-delay case has no valid result after renderer crashes.',
    'they certify the centre path only.':
    'they query sampled centre cells only; continuous path coverage is unproved.'
}
for old,new in edits.items():
    if s.count(old)!=1:
        raise RuntimeError('Expected exactly one target: '+old[:90])
    s=s.replace(old,new)
p.write_text(s,encoding='utf-8')
