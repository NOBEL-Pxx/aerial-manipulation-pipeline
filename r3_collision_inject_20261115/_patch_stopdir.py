import pathlib

f = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\audit_stop_direction.py")
t = f.read_text(encoding="utf-8")
pairs = [
    ("            isotropic_end=d_iso[-1] - RENV['worst'] - EPS[key],\n"
     "            directional_end=d_dir[-1] - RENV['worst'] - EPS[key],",
     "            isotropic_end=d_iso[-1] - RENV['worst'] - EPS[key],\n"
     "            directional_end=d_dir[-1] - RENV['worst'] - EPS[key],\n"
     "            projection_end=d_proj[-1] - RENV['worst'] - EPS[key],"),
    ("        for reading in ('isotropic', 'directional', 'stop_set'):",
     "        for reading in ('isotropic', 'directional', 'projection', 'stop_set'):"),
    ("                          min_dir=round(min(r['readings']['zero']['directional'] for r in sub), 4),",
     "                          min_dir=round(min(r['readings']['zero']['directional'] for r in sub), 4),\n"
     "                          min_proj=round(min(r['readings']['zero']['projection'] for r in sub), 4),"),
    ("             directional=round(r['readings']['zero']['directional'], 4),",
     "             directional=round(r['readings']['zero']['directional'], 4),\n"
     "             projection=round(r['readings']['zero']['projection'], 4),"),
    ("             dir_end=round(r['readings']['zero']['directional_end'], 4))",
     "             dir_end=round(r['readings']['zero']['directional_end'], 4),\n"
     "             proj_end=round(r['readings']['zero']['projection_end'], 4))"),
]
for old, new in pairs:
    assert t.count(old) == 1, old[:50]
    t = t.replace(old, new)
f.write_text(t, encoding="utf-8")
print("patched")
