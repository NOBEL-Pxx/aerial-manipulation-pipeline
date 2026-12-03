import json, struct, sys, os

path = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch\unity\Assets\StreamingAssets\lzu_yuzhong_demo_v3.glb"
with open(path, "rb") as f:
    data = f.read()
magic, ver, length = struct.unpack_from("<III", data, 0)
off = 12
chunks = []
while off < length:
    clen, ctype = struct.unpack_from("<II", data, off)
    chunks.append((ctype, data[off+8:off+8+clen]))
    off += 8 + clen
gltf = json.loads(chunks[0][1].decode("utf-8"))
bin_chunk = chunks[1][1] if len(chunks) > 1 else b""

print("== materials ==")
for i, m in enumerate(gltf.get("materials", [])):
    print(i, json.dumps(m, ensure_ascii=False))

print("\n== attribute key statistics ==")
keys = {}
for m in gltf.get("meshes", []):
    for p in m.get("primitives", []):
        for k in p.get("attributes", {}).keys():
            keys[k] = keys.get(k, 0) + 1
print(keys)
print("meshes=%d nodes=%d accessors=%d" % (len(gltf.get("meshes", [])), len(gltf.get("nodes", [])), len(gltf.get("accessors", []))))

print("\n== node names + POSITION bounds (first 24) ==")
accs = gltf["accessors"]
node_mesh = {}
for n in gltf.get("nodes", []):
    if "mesh" in n:
        node_mesh[n.get("name", "?")] = n["mesh"]
shown = 0
for name, mi in node_mesh.items():
    mesh = gltf["meshes"][mi]
    for p in mesh.get("primitives", []):
        a = accs[p["attributes"]["POSITION"]]
        mn = a.get("min"); mx = a.get("max")
        print("%-22s min=%s max=%s" % (name[:22], mn, mx))
        shown += 1
        break
    if shown >= 24:
        break
