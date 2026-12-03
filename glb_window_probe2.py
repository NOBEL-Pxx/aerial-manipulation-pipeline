# 第二版：三角形级分面。只统计"三个顶点都是窗色"的三角形，
# 再按面法线把立面分成 +X/-X/+Z/-Z 四组，在每组里读水平分格与层高。
import json, struct, math, collections

PATH = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch\unity\Assets\StreamingAssets\lzu_yuzhong_demo_v3.glb"
with open(PATH, "rb") as f:
    data = f.read()
off = 12
chunks = []
length = struct.unpack_from("<III", data, 0)[2]
while off < length:
    clen, ctype = struct.unpack_from("<II", data, off)
    chunks.append((ctype, data[off + 8:off + 8 + clen]))
    off += 8 + clen
gltf = json.loads(chunks[0][1].decode("utf-8"))
BIN = chunks[1][1]

COMP = {5121: ('B', 1, 255.0), 5123: ('H', 2, 65535.0), 5125: ('I', 4, None), 5126: ('f', 4, None)}
NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def acc(idx):
    a = gltf["accessors"][idx]
    bv = gltf["bufferViews"][a["bufferView"]]
    fmt, size, norm = COMP[a["componentType"]]
    n = NCOMP[a["type"]]
    stride = bv.get("byteStride") or size * n
    base = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
    out = []
    for i in range(a["count"]):
        o = base + i * stride
        v = struct.unpack_from("<" + fmt * n, BIN, o)
        if norm:
            v = tuple(x / norm for x in v)
        out.append(v)
    return out


def lum(c):
    return 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]


node = None
for n in gltf.get("nodes", []):
    if "mesh" in n and ("tianshan" in n.get("name", "").lower() or "天山" in n.get("name", "")):
        node = n
        break
if node is None:
    raise SystemExit("tianshan node not found")

mesh = gltf["meshes"][node["mesh"]]
print("node = %s" % node["name"])

for p in mesh["primitives"]:
    pos = acc(p["attributes"]["POSITION"])
    col = acc(p["attributes"]["COLOR_0"])
    nrm = acc(p["attributes"]["NORMAL"]) if "NORMAL" in p["attributes"] else None
    idxs = acc(p["indices"]) if "indices" in p else None
    if idxs is None:
        idxs = [(i,) for i in range(len(pos))]

    lums = [lum(c) for c in col]
    thr = sorted(lums)[len(lums) // 2]   # 双峰之间

    # 按面法线主轴分组
    groups = collections.defaultdict(list)
    for t in range(0, len(idxs) - 2, 3):
        tri = [idxs[t][0], idxs[t + 1][0], idxs[t + 2][0]]
        if any(lums[i] >= thr for i in tri):
            continue                      # 只留全窗色三角形
        ps = [pos[i] for i in tri]
        if nrm is not None:
            ax = sum(nrm[i][0] for i in tri)
            az = sum(nrm[i][2] for i in tri)
        else:
            ax, az = 0, 0
        if abs(ax) >= abs(az):
            key = "+X" if ax >= 0 else "-X"
        else:
            key = "+Z" if az >= 0 else "-Z"
        groups[key].extend(ps)

    print("\nprimitive verts=%d  window triangles grouped: %s" % (len(pos), {k: len(v) for k, v in groups.items()}))

    for key, pts in groups.items():
        horiz = []
        vert = []
        for q in pts:
            if key in ("+X", "-X"):
                horiz.append(q[2]); vert.append(q[1])
            else:
                horiz.append(q[0]); vert.append(q[1])
        hset = sorted(set(round(h, 2) for h in horiz))
        vset = sorted(set(round(v, 2) for v in vert))
        # 只留出现频繁的水平/竖向边界（分格线与窗顶窗底）
        hc = collections.Counter(round(h, 2) for h in horiz)
        vc = collections.Counter(round(v, 2) for v in vert)
        hs = sorted([k for k, c in hc.items() if c >= 4])
        vs = sorted([k for k, c in vc.items() if c >= 4])
        hd = [round(hs[i + 1] - hs[i], 2) for i in range(len(hs) - 1)]
        vd = [round(vs[i + 1] - vs[i], 2) for i in range(len(vs) - 1)]
        print("  %s  horiz edges=%d  vert edges=%d" % (key, len(hs), len(vs)))
        print("    horiz: %s" % hs[:16])
        print("    h-gaps: %s" % hd[:16])
        print("    vert : %s" % vs[:16])
        print("    v-gaps: %s" % vd[:16])
