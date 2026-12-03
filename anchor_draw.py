# 把 4 个锚点按各自相机正算出的屏幕位置画到实际画面上，逐点核对"预测位置是否真的落在对应楼上"。
import math, os
from PIL import Image, ImageDraw, ImageFont

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"

USD_EYE = (160.10, -332.35, 59.80); USD_TGT = (125.59, -424.38, 41.39)
USD_F, USD_HA, USD_VA = 25.62, 36.0, 20.25
UNI_EYE = (339.7, 59.8, 209.4); UNI_TGT = (249.7, 11.8, -30.6)
UNI_VFOV = 60.0

ANCHORS = [
    ("Tianshan",   (109.1, -546.4, 12.8)),
    ("Kunlun-Lib", (-196.0, -658.0, 14.5)),
    ("Helan",      (-47.4, -545.0, 12.2)),
    ("Museum",     (-263.8, -777.0, 6.3)),
]

def sub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def dot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def cross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def norm(a):
    l=math.sqrt(dot(a,a)); return (a[0]/l,a[1]/l,a[2]/l)

def basis(eye, tgt, up):
    f=norm(sub(tgt,eye)); r=norm(cross(up,f)) if up[1]==1 else norm(cross(f,up)); u=cross(r,f) if up[1]==0 else cross(f,r)
    return f,r,u

fb,rb,ub = basis(USD_EYE, USD_TGT, (0,0,1))
fu,ru,uu = basis(UNI_EYE, UNI_TGT, (0,1,0))

def proj(P, eye, f, r, u, hfov, vfov):
    v = sub(P, eye); df, dr, du = dot(v,f), dot(v,r), dot(v,u)
    az = math.degrees(math.atan2(dr, df)); el = math.degrees(math.atan2(du, df))
    th, tv = math.tan(math.radians(hfov)/2), math.tan(math.radians(vfov)/2)
    return 0.5 + math.tan(math.radians(az))/(2*th), 0.5 - math.tan(math.radians(el))/(2*tv), az, el

usd_h = 2*math.degrees(math.atan(USD_HA/(2*USD_F))); usd_v = 2*math.degrees(math.atan(USD_VA/(2*USD_F)))

def mark(img_path, out_path, side):
    im = Image.open(img_path).convert("RGB")
    W, H = im.size
    d = ImageDraw.Draw(im)
    if side == "usd":
        hf, vf = usd_h, usd_v
        for name, P in ANCHORS:
            x, y, az, el = proj(P, USD_EYE, fb, rb, ub, hf, vf)
            if not (0 <= x <= 1 and 0 <= y <= 1): continue
            px, py = x*W, y*H
            d.ellipse([px-9, py-9, px+9, py+9], outline=(255,40,40), width=3)
            d.text((px+12, py-6), "%s %.0f%%" % (name, x*100), fill=(255,240,80))
    else:
        uni_h = 2*math.degrees(math.atan(math.tan(math.radians(UNI_VFOV)/2)*(W/H)))
        for name, P in ANCHORS:
            Pu = (P[0]+179.6, P[2], P[1]+541.75)
            x, y, az, el = proj(Pu, UNI_EYE, fu, ru, uu, uni_h, UNI_VFOV)
            if not (0 <= x <= 1 and 0 <= y <= 1): continue
            px, py = x*W, y*H
            d.ellipse([px-9, py-9, px+9, py+9], outline=(255,40,40), width=3)
            d.text((px+12, py-6), "%s %.0f%%" % (name, x*100), fill=(255,240,80))
    im.save(out_path)
    print("saved", os.path.relpath(out_path, DIR1), im.size)

DIR1 = DIR
mark(os.path.join(DIR, "isaac_campus_view34.png"), os.path.join(DIR, "anchor_isaac.png"), "usd")
mark(os.path.join(DIR, "px27_on.png"), os.path.join(DIR, "anchor_unity.png"), "uni")
