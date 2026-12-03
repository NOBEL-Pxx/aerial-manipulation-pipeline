# 第三版：专查"水平方向到底有没有竖梃"。
# 做法：先把窗色三角形按楼层(y)分组，再在每一层内沿水平轴按 1cm 分箱标记覆盖，
# 统计连续未覆盖段（=竖梃空缺）的宽度与位置。若空隙恒为 0，说明是连续横带、贴图不应画竖梃。
import json, struct, collections

PATH = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch\unity\Assets\StreamingAssets\lzu_yuzhong_demo_v3.glb"
with open(PATH, "rb") as f:
    data = f.read()
length = struct.unpack_from("<III", data, 0)[2]
off = 12
chunks = []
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
        v = struct.unpack_from("<" + fmt * n, BIN, base + i * stride)
        if norm:
            v = tuple(x / norm for x in v)
        out.append(v)
    return out


def lum(c):
    return 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]


node = None
for n in gltf.get("nodes", []):
    nm = n.get("name", "").lower()
    if "mesh" in n and ("tianshan" in nm or "天山" in nm):
        node = n
        break
if node is None:
    raise SystemExit("tianshan node not found")

mesh = gltf["meshes"][node["mesh"]]
print("node = %s" % node["name"])

BIN_M = 0.01  # 1cm

for p in mesh["primitives"]:
    pos = acc(p["attributes"]["POSITION"])
    col = acc(p["attributes"]["COLOR_0"])
    nrm = acc(p["attributes"]["NORMAL"]) if "NORMAL" in p["attributes"] else None
    idxs = acc(p["indices"]) if "indices" in p else None
    if idxs is None:
        idxs = [(i,) for i in range(len(pos))]
    lums = [lum(c) for c in col]
    thr = sorted(lums)[len(lums) // 2]

    # 收集全窗色三角形，按立面 + 楼层分组
    buckets = collections.defaultdict(list)  # (face, floor_index) -> [(hmin,hmax)]
    yvals = []
    for t in range(0, len(idxs) - 2, 3):
        tri = [idxs[t][0], idxs[t + 1][0], idxs[t + 2][0]]
        if any(lums[i] >= thr for i in tri):
            continue
        ps = [pos[i] for i in tri]
        if nrm is not None:
            ax = sum(nrm[i][0] for i in tri)
            az = sum(nrm[i][2] for i in tri)
        else:
            ax, az = 0, 0
        face = ("+X" if ax >= 0 else "-X") if abs(ax) >= abs(az) else ("+Z" if az >= 0 else "-Z")
        if face in ("+X", "-X"):
            h = [q[2] for q in ps]
        else:
            h = [q[0] for q in ps]
        ymin = min(q[1] for q in ps); ymax = max(q[1] for q in ps)
        fi = int(round((ymin - 2.2) / 3.83))
        buckets[(face, fi)].append((min(h), max(h), ymin, ymax))
        yvals.append(ymin)

    print("\n=== primitive verts=%d ===" % len(pos))
    floor_y = sorted(set(round(v, 1) for v in yvals))
    print("distinct window-bottom y (rounded 0.1): %s" % floor_y[:12])

    gap_stats = collections.Counter()
    for key in sorted(buckets):
        segs = buckets[key]
        hmin = min(s[0] for s in segs); hmax = max(s[1] for s in segs)
        nb = int((hmax - hmin) / BIN_M) + 1
        cov = [0] * nb
        for s in segs:
            a = int((s[0] - hmin) / BIN_M)
            b = int((s[1] - hmin) / BIN_M)
            for i in range(max(0, a), min(nb, b + 1)):
                cov[i] = 1
        # 找连续未覆盖段（排除首尾）
        gaps = []
        i = 0
        while i < nb:
            if cov[i] == 0:
                j = i
                while j < nb and cov[j] == 0:
                    j += 1
                if 0 < i and j < nb:
                    gaps.append((round(hmin + i * BIN_M, 2), round((j - i) * BIN_M, 3)))
                i = j
            else:
                i += 1
        for g in gaps:
            gap_stats[g[1]] += 1
        print("  %-3s floor%d  h=[%.2f,%.2f]  segs=%d  inner_gaps=%d  widths=%s"
              % (key[0], key[1], hmin, hmax, len(segs), len(gaps),
                 sorted(set(g[1] for g in gaps))[:8]))

    print("\n--- gap width histogram (top) ---")
    for w, c in gap_stats.most_common(10):
        print("   width=%.3f m  count=%d" % (w, c))
