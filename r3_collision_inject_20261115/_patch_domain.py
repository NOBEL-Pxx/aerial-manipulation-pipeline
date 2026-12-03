from pathlib import Path

R = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115")
helper = '''

def permit_index(tl, n):
    """Raw index of the certificate in force at each frame, or -1 when none permits.

    The timeline keeps every certificate, refusals included, so a frame under a
    refused certificate is -1 and not the previous permit's: a refusal certifies
    nothing, which is the domain the frame-level audit decides (30,636 frames)."""
    idx = np.full(n, -1, int)
    k = 0
    last = -1
    for i in range(n):
        while k < len(tl) and tl[k][0] <= i:
            last = k
            k += 1
        if last >= 0 and tl[last][1] != 'blocked':
            idx[i] = last
    return idx
'''

# ---- handover --------------------------------------------------------------
p = R / 'audit_handover.py'
t = p.read_text(encoding='utf-8')
a = ("    raw = in_force(tl, n)\n"
     "    # same domain as the frame-level audit: a certificate whose verdict is\n"
     "    # 'blocked' certifies nothing, so the frames under it are not decided\n"
     "    blocked = np.array([bool(raw[i] >= 0 and tl[raw[i]][1] == 'blocked') for i in range(n)])\n"
     "    fidx = np.where(blocked, -1, raw)\n")
b = ("    raw = permit_index(tl, n)      # the frame-level audit's domain\n"
     "    blocked = raw < 0\n"
     "    fidx = raw\n")
assert t.count(a) == 1
t = t.replace(a, b)
t = t.replace("frames_any_cert=int((raw >= 0).sum())", "frames_any_cert=int((raw >= 0).sum())")
anch = "def scan(rel):"
assert t.count(anch) == 1
t = t.replace(anch, helper.strip('\n') + "\n\n\ndef scan(rel):")
p.write_text(t, encoding='utf-8')
print('handover patched')

# ---- equivalence -----------------------------------------------------------
p = R / 'audit_index_equiv.py'
t = p.read_text(encoding='utf-8')
t = t.replace("from audit_monitor_lead import frames_of, in_force, trees            # noqa: E402",
              "from audit_monitor_lead import frames_of, trees                      # noqa: E402")
a = "    fidx = in_force(tl, len(pos))\n"
b = "    fidx = permit_index(tl, len(pos))\n"
assert t.count(a) == 1
t = t.replace(a, b)
anch = "def one(rel):"
assert t.count(anch) == 1
t = t.replace(anch, helper.strip('\n') + "\n\n\ndef one(rel):")
p.write_text(t, encoding='utf-8')
print('equiv patched')
