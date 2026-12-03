from pathlib import Path
import re
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
import fra_lib as fl
xml = fl.XML.read_text(encoding="utf-8")
solref, solimp, friction = ("0.04 1.0", "0.8 0.90 0.010", "0.5 0.1 0.1")
replacement = (
    f'<geom name="wall_geom" type="box" size="0.18 0.025 0.22" '
    f'solref="{solref}" solimp="{solimp}" friction="{friction}" '
    f'contype="2" conaffinity="1" rgba="0.7 0.7 0.7 0.5"/>'
)
xml2 = re.sub(r'<geom name="wall_geom"[^>]*/>', replacement, xml)
for line in xml2.splitlines():
    if "wall_geom" in line or "friction" in line:
        print(repr(line))
print("--- nominal ---")
solref, solimp, friction = ("0.02 1.0", "0.9 0.95 0.001", "0.9 0.95 0.001")
replacement = (
    f'<geom name="wall_geom" type="box" size="0.18 0.025 0.22" '
    f'solref="{solref}" solimp="{solimp}" friction="{friction}" '
    f'contype="2" conaffinity="1" rgba="0.7 0.7 0.7 0.5"/>'
)
xml3 = re.sub(r'<geom name="wall_geom"[^>]*/>', replacement, xml)
for line in xml3.splitlines():
    if "wall_geom" in line or "friction" in line:
        print(repr(line))
