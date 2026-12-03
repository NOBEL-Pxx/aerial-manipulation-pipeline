# 测 GLB 里窗洞的真实几何周期，而不是继续假设 4.8 m / 3.6 m。
# 窗是用顶点色画出来的：墙接近纯白，窗是深色。所以沿立面轴统计"深色顶点"的分布，
# 峰与峰的间距就是窗间距，峰宽就是窗宽。
import json, struct, sys, math

PATH = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch\unity\Assets\StreamingAssets\lzu_yuzhong_demo_v3.glb"

with open(PATH, "rb") as f:
    data = f.read()
magic, ver, length = struct.unpack_from("<III", data, 0)
off = 12
chunks = []
while off < length:
    clen, ctype = struct.unpack_from("<II", data, off)
    chunks.append((ctype, data[off + 8:off + 8 + clen]))
    off += 8 + clen
gltf = json.loads(chunks[0][1].decode("utf-8"))
BIN = chunks[1][1] if len(chunks) > 1 else b""

COMP = {5120: ('b', 1, False), 5121: ('B', 1, True), 5122: ('h', 2, False),
        5123: ('H', 2, True), 5125: ('I', 4, False), 5126: ('f', 4, False)}
NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def read_accessor(idx):
    a = gltf["accessors"][idx]
    bv = gltf["bufferViews"][a["bufferView"]]
    fmt, size, norm = COMP[a["componentType"]]
    n = NCOMP[a["type"]]
    stride = bv.get("byteStride") or size * n
    base = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
    cnt = a["count"]
    out = []
    for i in range(cnt):
        o = base + i * stride
        vals = struct.unpack_from("<" + fmt * n, BIN, o)
        if norm:
            mx = 255.0 if size == 1 else 65535.0
            vals = tuple(v / mx for v in vals)
        out.append(vals)
    return out


def lum(c):
    r, g, b = c[0], c[1], c[2]
    return 0.2126 * r + 0.7152 * g + 0.0722 * b


# 找目标节点
targets = []
for node in gltf.get("nodes", []):
    if "mesh" not in node:
        continue
    nm = node.get("name", "")
    if ("tianshan" in nm.lower()) or ("天山" in nm) or nm.startswith("osm_"):
        targets.append((nm, node["mesh"]))


def hist(values, binw):
    if not values:
        return []
    lo, hi = min(values), max(values)
    nb = max(1, int(math.ceil((hi - lo) / binw)) + 1)
    counts = [0] * nb
    for v in values:
        k = int((v - lo) / binw)
        if 0 <= k < nb:
            counts[k] += 1
    return [(lo + (i + 0.5) * binw, c) for i, c in enumerate(counts) if c > 0]


def peaks(h, min_frac=0.12):
    if not h:
        return []
    mx = max(c for _, c in h)
    thr = mx * min_frac
    out = []
    for i in range(len(h)):
        if h[i][1] < thr:
            continue
        if 0 < i < len(h) - 1 and (h[i][1] < h[i - 1][1] or h[i][1] < h[i + 1][1]):
            continue
        out.append(h[i])
    # 合并过近的峰（<0.6 m）
    merged = []
    for p in out:
        if merged and p[0] - merged[-1][0] < 0.6:
            if p[1] > merged[-1][1]:
                merged[-1] = p
        else:
            merged.append(p)
    return merged


def gaps(pl):
    return [round(pl[i + 1][0] - pl[i][0], 2) for i in range(len(pl) - 1)]


print("== candidate nodes: %d ==" % len(targets))
for nm, mi in targets[:6]:
    print("  ", nm, "mesh", mi)

# 主测：天山堂
main = None
for nm, mi in targets:
    if "tianshan" in nm.lower() or "天山" in nm:
        main = (nm, mi)
        break
if main is None and targets:
    main = targets[0]

print("\n== main node: %s ==" % main[0])
mesh = gltf["meshes"][main[1]]
for pi, p in enumerate(mesh.get("primitives", [])):
    attrs = p["attributes"]
    if "COLOR_0" not in attrs:
        print("  primitive %d: no COLOR_0, skip" % pi)
        continue
    pos = read_accessor(attrs["POSITION"])
    col = read_accessor(attrs["COLOR_0"])
    print("  primitive %d verts=%d color_comp=%d" % (pi, len(pos), len(col[0])))

    # 亮度直方图（判断墙/窗分离是否明显）
    lh = hist([lum(c) for c in col], 0.05)
    print("  luminance histogram:")
    for v, c in lh:
        bar = "#" * min(60, int(c / 20))
        print("    %4.2f  %5d  %s" % (v, c, bar))

    # 窗 = 深色顶点（亮度取在双峰之间）
    lums = sorted(lum(c) for c in col)
    med = lums[len(lums) // 2]
    thr = med
    dark = [(pos[i], col[i]) for i in range(len(pos)) if lum(col[i]) < thr]
    print("  median lum=%.3f -> dark verts=%d / %d" % (med, len(dark), len(pos)))
    if not dark:
        continue
    xs = [d[0][0] for d in dark]
    ys = [d[0][1] for d in dark]
    zs = [d[0][2] for d in dark]
    print("  dark bbox x=[%.2f,%.2f] y=[%.2f,%.2f] z=[%.2f,%.2f]" %
          (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs)))

    for axis, vals in (("x", xs), ("y", ys), ("z", zs)):
        h = hist(vals, 0.2)
        pl = peaks(h)
        print("  %s: %d distinct bins, top peaks:" % (axis, len(h)))
        for v, c in pl[:14]:
            print("    %.2f  %d" % (v, c))
        print("    gaps: %s" % gaps(pl[:14]))
