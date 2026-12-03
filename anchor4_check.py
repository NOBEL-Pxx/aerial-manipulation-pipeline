# -*- coding: utf-8 -*-
"""4 锚点验证：同一相机参数下，把 4 栋楼的世界坐标投影到两套渲染的像素坐标。

相机：eye=(339.70,59.80,209.40) look=(305.19,41.39,117.37) vFOV=43.13（Unity 世界坐标）
Isaac /World/Campus/Cameras/CampusView 同参（已换算 Unity 轴）。
USD→Unity：x=usd_x+179.6, y=usd_z, z=usd_y+541.75
"""
from PIL import Image, ImageDraw
import math, os

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"

EYE = (339.70, 59.80, 209.40)
LOOK = (305.19, 41.39, 117.37)
VFOV = 43.13

# USD 坐标（usd_anchor_centers.py 实测 world AABB 中心）
ANCHORS = [
    ("A1 天山堂", (109.1, -546.4, 12.8)),
    ("A2 昆仑堂图书馆", (-196.0, -658.0, 14.5)),
    ("A3 校史馆博物馆", (-263.8, -777.0, 6.3)),
    ("A4 闻韶楼", (496.8, -915.1, 8.0)),
]


def usd_to_unity(p):
    return (p[0] + 179.6, p[2], p[1] + 541.75)


def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    n = math.sqrt(dot(a, a))
    return (a[0] / n, a[1] / n, a[2] / n)


def project(P, W, H):
    fwd = norm(sub(LOOK, EYE))
    right = norm(cross(fwd, (0, 1, 0)))
    up = cross(right, fwd)
    d = sub(P, EYE)
    x = dot(d, right)
    y = dot(d, up)
    z = dot(d, fwd)
    if z <= 0:
        return None
    ty = math.tan(math.radians(VFOV) / 2)
    tx = ty * (W / H)
    px = (x / (z * tx) + 1) * 0.5 * W
    py = (1 - (y / (z * ty) + 1) * 0.5) * H
    return px, py


def annotate(img_path, out_path):
    im = Image.open(img_path).convert("RGB")
    W, H = im.size
    d = ImageDraw.Draw(im)
    pts = []
    for name, usd in ANCHORS:
        u = usd_to_unity(usd)
        px = project(u, W, H)
        if px is None:
            print(name, "behind"); continue
        pts.append((name, px, u))
        x, y = px
        d.line([(x - 22, y), (x + 22, y)], fill=(255, 40, 40), width=2)
        d.line([(x, y - 22), (x, y + 22)], fill=(255, 40, 40), width=2)
        d.ellipse([x - 5, y - 5, x + 5, y + 5], outline=(255, 255, 0), width=2)
        d.text((x + 26, y - 8), name, fill=(255, 255, 0))
    im.save(out_path)
    return pts, (W, H)


print("=== 投影结果（像素）")
for name, usd in ANCHORS:
    u = usd_to_unity(usd)
    print("%-16s unity=%s" % (name, tuple(round(v, 2) for v in u)))

p1, s1 = annotate(os.path.join(DIR, "unity_view_isaac_cam.png"), os.path.join(DIR, "anchor4_unity.png"))
print("unity size", s1)
for name, px, u in p1:
    print("  %-16s px=(%.1f,%.1f)" % (name, px[0], px[1]))

# Isaac 视口：从整窗截图裁出视口区域
isaac_full = os.path.join(DIR, "isaac_view43.png")
im = Image.open(isaac_full).convert("RGB")
box = (224, 75, 1637, 891)   # 与 dual_win39 同一换算（2520x1286 口径推广到 2528x1310）
vp = im.crop(box)
vp_path = os.path.join(DIR, "isaac_view43_vp.png")
vp.save(vp_path)
print("isaac viewport", vp.size)
p2, s2 = annotate(vp_path, os.path.join(DIR, "anchor4_isaac.png"))
for name, px, u in p2:
    print("  %-16s px=(%.1f,%.1f)" % (name, px[0], px[1]))

# 存一份相对间距/方位角比较表
print("\n=== 相对几何（世界坐标，两套资产同源，应完全一致）")
base = usd_to_unity(ANCHORS[0][1])
for name, usd in ANCHORS[1:]:
    u = usd_to_unity(usd)
    de, dn = u[0] - base[0], u[2] - base[2]
    dist = math.sqrt(de * de + dn * dn)
    az = math.degrees(math.atan2(de, -dn)) % 360
    print("%-16s 相对天山堂 dE=%+.2f m dN=%+.2f m 距离=%.2f m 方位角=%.2f°" % (name, de, dn, dist, az))
