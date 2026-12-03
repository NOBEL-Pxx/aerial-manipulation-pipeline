import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import mujoco
import fra_lib as fl
import re
xml = fl.XML.read_text(encoding="utf-8")
xml2 = re.sub(r'<geom name="wall_geom"[^>]*/>',
    '<geom name="wall_geom" type="box" size="0.18 0.025 0.22" friction="0.9 0.95 0.001" contype="2" conaffinity="1"/>', xml)
m = mujoco.MjModel.from_xml_string(xml2)
print("friction attr", m.geom_friction[m.geom("wall_geom").id])
print("xml line", [l for l in m.to_xml().splitlines() if "wall_geom" in l])
# clear and set
m.geom_friction[m.geom("wall_geom").id] = [0.9, 0.95, 0.001]
print("after set", m.geom_friction[m.geom("wall_geom").id])
