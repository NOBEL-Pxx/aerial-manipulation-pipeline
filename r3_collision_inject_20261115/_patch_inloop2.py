"""Second in-loop patch: decision-tick cadence, minimum speed, unknown-cell policy."""
from pathlib import Path
import ast

P = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\campus_inspection.py")
text = P.read_text(encoding="utf-8")


def sub(old, new):
    global text
    assert text.count(old) == 1, f"anchor count {text.count(old)}: {old[:60]!r}"
    text = text.replace(old, new, 1)


sub('STOP_LOOKAHEAD_S = float(os.environ.get("WM_PROSPECTIVE_LOOKAHEAD_S", "0.4"))',
    '''STOP_LOOKAHEAD_S = float(os.environ.get("WM_PROSPECTIVE_LOOKAHEAD_S", "0.4"))
# The certificate gates motion, not the decision to hover: below this speed the
# vehicle is already at rest and the stop it would execute is the one it is in.
PROSP_MIN_SPEED = float(os.environ.get("WM_PROSPECTIVE_MIN_SPEED_M_S", "0.05"))
# An unlabelled cell on the braking sweep vetoes at epsilon=0; 'allow' keeps the
# occupied veto only, which is the epsilon-infinite reading.
PROSP_UNKNOWN_VETO = os.environ.get("WM_PROSPECTIVE_UNKNOWN", "veto") == "veto"''')

sub('''                cert = None
                if PROSPECTIVE_MODE and fixed_stop_anchor is None:
                    cert = index.stop_certificate(position(), velocity(),
                                                  lookahead=STOP_LOOKAHEAD_S)''',
    '''                cert = None
                if PROSPECTIVE_MODE and fixed_stop_anchor is None \\
                        and tick % 24 == 0 \\
                        and float(np.linalg.norm(velocity())) >= PROSP_MIN_SPEED:
                    cert = index.stop_certificate(position(), velocity(),
                                                  lookahead=STOP_LOOKAHEAD_S,
                                                  unknown_vetoes=PROSP_UNKNOWN_VETO)''')

P.write_text(text, encoding="utf-8")
ast.parse(text)
print("patched campus_inspection:", len(text), "bytes")

Q = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\live_index.py")
t = Q.read_text(encoding="utf-8")
old = """    def stop_certificate(self, position, velocity, radius=.4330, latency=.467,
                         decel=2.85, lookahead=.0, step=.02):"""
new = """    def stop_certificate(self, position, velocity, radius=.4330, latency=.467,
                         decel=2.85, lookahead=.0, step=.02, unknown_vetoes=True):"""
assert t.count(old) == 1
t = t.replace(old, new)
old2 = """        verdict = ('certified' if occupied == 0 and unknown == 0
                   else 'occupied' if occupied else 'unknown')"""
new2 = """        verdict = ('certified' if occupied == 0 and (unknown == 0 or not unknown_vetoes)
                   else 'occupied' if occupied else 'unknown')"""
assert t.count(old2) == 1
t = t.replace(old2, new2)
Q.write_text(t, encoding="utf-8")
ast.parse(t)
print("patched live_index:", len(t), "bytes")
