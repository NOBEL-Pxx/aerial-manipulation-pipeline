import numpy as np
from pathlib import Path

D = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\collision_S2_static")
tr = np.load(D / "flight.npy")
c = np.array([7.529, -26.969, 8.000])
h = np.array([2.5, 2.5, 4.0])

OFFSET = 231          # flight.npy index = simulator frame - 231


def clr(p):
    d = np.abs(p - c) - h
    dm = np.maximum(d, 0.0)
    dist = np.linalg.norm(dm, axis=-1)
    inside = np.all(d <= 0, axis=-1)
    dist[inside] = 0.0
    return dist


d_all = clr(tr)
print(f"npy frames = {len(tr)},  implies simulator frames {OFFSET}..{OFFSET + len(tr) - 1}")
print(f"npy[1974] = {np.round(tr[1974], 3)}   (should match contact frame 2205 pos)")
print(f"global min = {d_all.min():.4f} m @ npy {int(d_all.argmin())} = sim {int(d_all.argmin()) + OFFSET}")
print(f"global max = {d_all.max():.4f} m @ npy {int(d_all.argmax())} = sim {int(d_all.argmax()) + OFFSET}")
print()

def band(sim_lo, sim_hi, label):
    lo = sim_lo - OFFSET
    hi = sim_hi - OFFSET + 1
    seg = d_all[lo:hi]
    print(f"{label}: sim [{sim_lo},{sim_hi}] = npy [{lo},{hi - 1}], n={len(seg)}")
    print(f"   min = {seg.min():.4f} m @ sim {lo + int(seg.argmin()) + OFFSET}")
    print(f"   max = {seg.max():.4f} m @ sim {lo + int(seg.argmax()) + OFFSET}")
    print(f"   mean = {seg.mean():.4f} m")
    print()

band(1974, 2204, "approach  (sim)")
band(2205, 2407, "contact   (sim)")
band(2205, 2407, "contact again")
band(2205, 2407, "----")
print("key simulator frames:")
for sim in (1974, 2100, 2205, 2261, 2356, 2407):
    i = sim - OFFSET
    if 0 <= i < len(tr):
        print(f"  sim {sim} (npy {i}): {d_all[i]:.4f} m   pos = {np.round(tr[i], 3)}")
