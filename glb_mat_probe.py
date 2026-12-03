import json
import struct
import sys

path = sys.argv[1]
with open(path, "rb") as f:
    data = f.read()

magic, version, length = struct.unpack("<III", data[:12])
print("magic=%08x version=%d length=%d filesize=%d" % (magic, version, length, len(data)))

off = 12
chunks = []
while off < len(data):
    clen, ctype = struct.unpack("<II", data[off:off + 8])
    chunks.append((ctype, off + 8, clen))
    off += 8 + clen

json_chunk = None
for ctype, start, clen in chunks:
    tag = "JSON" if ctype == 0x4E4F534A else ("BIN" if ctype == 0x004E4942 else hex(ctype))
    print("chunk %s len=%d" % (tag, clen))
    if ctype == 0x4E4F534A:
        json_chunk = data[start:start + clen]

gltf = json.loads(json_chunk.decode("utf-8"))

print("\n--- top level counts ---")
for k in ("scenes", "nodes", "meshes", "materials", "textures", "images",
          "accessors", "bufferViews", "extensionsUsed"):
    v = gltf.get(k)
    print("%-14s %s" % (k, len(v) if isinstance(v, list) else v))

print("\n--- materials ---")
mats = gltf.get("materials", [])
if not mats:
    print("(none) -> glTFast will generate a single default material")
for i, m in enumerate(mats):
    pbr = m.get("pbrMetallicRoughness", {})
    print("[%d] name=%r baseColor=%s metallic=%s roughness=%s alphaMode=%s"
          % (i, m.get("name"),
             pbr.get("baseColorFactor"),
             pbr.get("metallicFactor"),
             pbr.get("roughnessFactor"),
             m.get("alphaMode")))

print("\n--- material usage per mesh ---")
mi = [0]
for i, mesh in enumerate(gltf.get("meshes", [])):
    prims = mesh.get("primitives", [])
    idx = [p.get("material") for p in prims]
    mi[0] += 1
    if i < 25:
        print("mesh[%d] %-28r prims=%d materials=%s"
              % (i, mesh.get("name"), len(prims), idx))
print("total meshes printed up to 25")

print("\n--- material index histogram ---")
hist = {}
for mesh in gltf.get("meshes", []):
    for p in mesh.get("primitives", []):
        k = p.get("material")
        hist[k] = hist.get(k, 0) + 1
for k in sorted(hist, key=lambda x: (x is None, x)):
    print("material %s : %d primitives" % (k, hist[k]))

print("\n--- first 40 node names ---")
for i, n in enumerate(gltf.get("nodes", [])[:40]):
    print("[%d] name=%r mesh=%s children=%s" % (i, n.get("name"), n.get("mesh"),
                                                len(n.get("children", []))))
