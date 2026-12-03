# -*- coding: utf-8 -*-
"""用 Overpass 查兰州大学各校区的 OSM 范围，校正影像中心。"""
import json, urllib.request, urllib.parse

Q = """
[out:json][timeout:60];
(
  node["name"~"兰州大学"](35.9,103.6,36.2,104.1);
  way["name"~"兰州大学"](35.9,103.6,36.2,104.1);
  relation["name"~"兰州大学"](35.9,103.6,36.2,104.1);
);
out tags center 60;
"""

def run(url):
    data = urllib.parse.urlencode({"data": Q}).encode()
    req = urllib.request.Request(url, data=data, headers={"User-Agent": "lzu-research/1.0"})
    with urllib.request.urlopen(req, timeout=90) as r:
        return json.loads(r.read().decode("utf-8"))

for host in ["https://overpass-api.de/api/interpreter",
             "https://overpass.kumi.systems/api/interpreter"]:
    try:
        j = run(host)
        print("source", host, "elements", len(j.get("elements", [])))
        break
    except Exception as e:
        print("fail", host, e)
        j = None

if j:
    for e in j["elements"]:
        t = e.get("tags", {})
        nm = t.get("name", "")
        c = e.get("center") or {"lat": e.get("lat"), "lon": e.get("lon")}
        print(f'{e["type"]:9s} id={e["id"]:<12d} {nm}  lat={c["lat"]:.6f} lon={c["lon"]:.6f}  '
              f'building={t.get("building", "-")} amenity={t.get("amenity", "-")}')
