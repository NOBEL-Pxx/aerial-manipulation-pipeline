# -*- coding: utf-8 -*-
"""probe_finger_stl.py -- 直接读 SO-101 手指的 STL 网格，算出指在连杆坐标系里的范围

不需要渲染、不需要上色：STL 顶点就是零件在连杆坐标系下的几何。

输出：动指 / 固定指的包围盒（min/max/尺寸/质心），
      以及"夹持面"的位置（沿两条指最靠近的那一侧）。
"""
import os
import struct
import numpy as np

BASE = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat"
ASSETS = os.path.join(BASE, "assets", "SO-ARM100", "Simulation", "SO101", "assets")


def read_stl(path):
    """读 STL：先按 ASCII 判断（含 vertex 关键字），否则按二进制解析"""
    data = open(path, "rb").read()
    if b"vertex" in data[:5000]:
        verts = []
        for line in data.decode("utf-8", "ignore").splitlines():
            line = line.strip()
            if line.startswith("vertex"):
                p = line.split()
                verts.append([float(p[1]), float(p[2]), float(p[3])])
        a = np.array(verts)
        return a.reshape(-1, 3, 3)
    # 二进制
    if len(data) < 84:
        raise RuntimeError("文件太小，不像 STL")
    n = struct.unpack_from("<I", data, 80)[0]
    expect = 84 + 50 * n
    if n == 0 or abs(expect - len(data)) > 8:
        # 头 80 字节不是标准结构时，按 (len-84)/50 估
        n = max(0, (len(data) - 84) // 50)
    off = 84
    out = np.zeros((n, 3, 3), dtype=np.float64)
    for i in range(n):
        off += 12                       # normal
        for k in range(3):
            x, y, z = struct.unpack_from("<fff", data, off)
            out[i, k] = (x, y, z)
            off += 12
        off += 2                        # attribute
    return out


def report(path, name):
    if not os.path.exists(path):
        print("缺失: %s" % path, flush=True)
        return None
    tri = read_stl(path)
    v = tri.reshape(-1, 3)
    mn, mx = v.min(axis=0), v.max(axis=0)
    size = mx - mn
    cen = v.mean(axis=0)
    print("=== %s ===" % name, flush=True)
    print("  文件: %s (%.1f KB, %d 三角面)" % (os.path.basename(path),
                                                os.path.getsize(path) / 1024, len(tri)), flush=True)
    print("  顶点 %d 个" % len(v), flush=True)
    print("  min = (%+.4f, %+.4f, %+.4f) m" % tuple(mn), flush=True)
    print("  max = (%+.4f, %+.4f, %+.4f) m" % tuple(mx), flush=True)
    print("  尺寸 = (%.4f, %.4f, %.4f) m" % tuple(size), flush=True)
    print("  质心 = (%+.4f, %+.4f, %+.4f) m" % tuple(cen), flush=True)
    # 主轴方向（判断"长条"朝哪）
    ax = int(np.argmax(size))
    print("  最长轴 = %s (%.1f mm)" % ("xyz"[ax], size[ax] * 1000), flush=True)
    return dict(path=path, mn=mn, mx=mx, size=size, cen=cen, tri=tri)


def main():
    print("目录: %s" % ASSETS, flush=True)
    files = sorted(os.listdir(ASSETS))
    print("可用 STL: %s" % [f for f in files if f.endswith(".stl")], flush=True)
    print("", flush=True)

    mov = None
    fixed = None
    for f in files:
        if f.startswith("moving_jaw"):
            mov = report(os.path.join(ASSETS, f), "动指 moving_jaw_so101_v1")
        elif f.startswith("wrist_roll_follower"):
            fixed = report(os.path.join(ASSETS, f), "固定指 wrist_roll_follower")

    print("", flush=True)
    if mov and fixed:
        # 两指各自在自己的连杆坐标系里；先看它们"朝哪边"靠近
        print("=== 判断两指的内侧面 ===", flush=True)
        for nm, d in (("动指", mov), ("固定指", fixed)):
            mn, mx, size = d["mn"], d["mx"], d["size"]
            # 取尺寸最小的那个轴 = 指的"厚度"方向，其两侧面就是夹持面
            thin = int(np.argmin(size))
            print("  %s: 最薄轴=%s(%.1f mm)  该轴范围 [%+.4f, %+.4f]"
                  % (nm, "xyz"[thin], size[thin] * 1000, mn[thin], mx[thin]), flush=True)
    print("DONE", flush=True)


if __name__ == "__main__":
    main()
