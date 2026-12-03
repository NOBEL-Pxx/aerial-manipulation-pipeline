# 定量核验（不依赖渲染与透视）：用 GLB 顶点 + CampusArtPass 同一套 UV 公式复算相位。
# 判据：几何窗色顶点的 v 小数部分必须落在贴图窗带 [0, 0.47] 的两个端点附近（0 与 0.47）。
# 若错位半个层高，会整体落到 0.5 附近 —— 这就是双影的数学原因。
import json, struct, collections

PATH = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch\unity\Assets\StreamingAssets\lzu_yuzhong_demo_v3.glb"
WIN_CELL, FLOOR_CELL, WIN_BASE = 1.2, 3.83, 2.2
WIN_H = 1.80                      # 实测窗高
WIN_V = WIN_H / FLOOR_CELL         # 0.47，贴图窗带占 v 的比例

data = open(PATH, "rb").read()
off, chunks = 12, []
total = struct.unpack_from("<III", data, 0)[2]
while off < total:
    clen, ctype = struct.unpack_from("<II", data, off)
    chunks.append((ctype, data[off + 8:off + 8 + clen]))
    off += 8 + clen
g = json.loads(chunks[0][1].decode("utf-8"))
BIN = chunks[1][1]
COMP = {5121: ("B", 1, 255.0), 5123: ("H", 2, 65535.0), 5125: ("I", 4, None), 5126: ("f", 4, None)}
NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def acc(i):
    a = g["accessors"][i]
    bv = g["bufferViews"][a["bufferView"]]
    fmt, size, norm = COMP[a["componentType"]]
    n = NCOMP[a["type"]]
    stride = bv.get("byteStride") or size * n
    base = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
    out = []
    for k in range(a["count"]):
        v = struct.unpack_from("<" + fmt * n, BIN, base + k * stride)
        out.append(tuple(x / norm for x in v) if norm else v)
    return out


node = next(n for n in g["nodes"] if "mesh" in n and "tianshan" in n.get("name", "").lower())
for p in g["meshes"][node["mesh"]]["primitives"]:
    pos, col, nrm = acc(p["attributes"]["POSITION"]), acc(p["attributes"]["COLOR_0"]), acc(p["attributes"]["NORMAL"])
    lums = [0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2] for c in col]
    thr = sorted(lums)[len(lums) // 2]

    vf_win, vf_wall = [], []
    u_samples = []
    for i, c in enumerate(lums):
        y = pos[i][1]
        v = (y - WIN_BASE) / FLOOR_CELL
        vf = v - int(v // 1.0) if v >= 0 else (v - int(v // 1.0))
        if c < thr:
            vf_win.append(vf)
        else:
            vf_wall.append(vf)
            # 立面顶点的水平坐标：东/西面用 z，南/北面用 x（与脚本一致）
            nn = nrm[i]
            h = pos[i][2] if abs(nn[0]) > abs(nn[2]) else pos[i][0]
            u_samples.append(h / WIN_CELL)

    def hist(vals, n=10):
        h = [0] * n
        for q in vals:
            h[min(n - 1, int(q * n))] += 1
        return h

    print("\n=== tianshan primitive ===")
    print("window verts=%d  wall verts=%d  WIN_V=%.3f" % (len(vf_win), len(vf_wall), WIN_V))
    hw = hist(vf_win)
    print("window verts v-fraction histogram (10 bins over v 0..1):")
    for b, c in enumerate(hw):
        print("  v %.2f-%.2f : %5d %s" % (b / 10.0, (b + 1) / 10.0, c, "#" * min(60, c // 2)))

    inside = sum(c for b, c in enumerate(hw) if b <= 4)   # 落在 0..0.5
    print("=> window verts inside band 0..%.2f : %d / %d = %.1f%%" % (
        WIN_V, inside, len(vf_win), 100.0 * inside / max(1, len(vf_win))))

    # 水平：把这些顶点按面分组，看 u 的小数部分是否对齐到格线（0 = 格边界附近）
    # 竖梃占 0.24 m / 1.2 m = 0.2，所以 frac(u) 靠近 0 或 1 表示落在梃/格线上
    fu = []
    for i, c in enumerate(lums):
        if c >= thr:
            continue
        nn = nrm[i]
        h = pos[i][2] if abs(nn[0]) > abs(nn[2]) else pos[i][0]
        fu.append(h / WIN_CELL)
    frac = sorted(set(round(q - int(q), 2) for q in fu))
    print("window verts horizontal u-fraction (unique, rounded):")
    print("  %s" % frac[:20])
    counts = collections.Counter(round(q - int(q), 1) for q in fu)
    print("  top: %s" % counts.most_common(8))
