# -*- coding: utf-8 -*-
"""候选锚点像素速查（Isaac 视口 1413x816，相机同 Unity abs view）。"""
import math

EYE = (339.70, 59.80, 209.40)
LOOK = (305.19, 41.39, 117.37)
VFOV = 43.13
W, H = 1413, 816


def n(a):
    m = math.sqrt(sum(v * v for v in a)); return tuple(v / m for v in a)
def sub(a, b): return tuple(a[i] - b[i] for i in range(3))
def dot(a, b): return sum(a[i] * b[i] for i in range(3))
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


fwd = n(sub(LOOK, EYE)); right = n(cross(fwd, (0, 1, 0))); up = cross(right, fwd)
ty = math.tan(math.radians(VFOV)/2); tx = ty*(W/H)

CANDS = [
    ("tianshan 天山堂",        (109.1, -546.4, 12.8)),
    ("helan 贺兰堂",           (-47.4, -545.0, 12.2)),
    ("kunlun 昆仑堂图书馆",     (-196.0, -658.0, 14.5)),
    ("museum 校史馆博物馆",     (-263.8, -777.0, 6.3)),
    ("wenshao 闻韶楼",         (496.8, -915.1, 8.0)),
    ("yongchi 游泳馆",         (-534.6, -350.5, 6.2)),
    ("zhilan 芝兰苑",          (-143.8, -351.7, 5.2)),
    ("gongyu 学生公寓1_2",      (-426.2, -507.3, 10.0)),
    ("gongyu34 学生公寓3_4",    (-528.6, -546.7, 10.0)),
    ("yuanban 院办",           (-407.8, -777.9, 8.0)),
    ("shulihe 数理核学组团",     (-824.6, -645.6, 14.0)),
]

for name, usd in CANDS:
    u = (usd[0]+179.6, usd[2], usd[1]+541.75)
    d = sub(u, EYE)
    x, y, z = dot(d, right), dot(d, up), dot(d, fwd)
    if z <= 0:
        print("%-24s behind camera" % name); continue
    px = ((x/(z*tx)+1)*0.5*W, (1-(y/(z*ty)+1)*0.5*H))
    inside = "IN " if (0 <= px[0] <= W and 0 <= px[1] <= H) else "OUT"
    print("%-24s %s px=(%6.1f,%6.1f) dist=%.1f m" % (name, inside, px[0], px[1], math.sqrt(dot(d, d))))
