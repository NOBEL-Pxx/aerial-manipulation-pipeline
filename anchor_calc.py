# 4 锚点闭合检验：同一份 GLB 资产在两侧坐标系下，用各自相机参数正算屏幕位置。
# 换算：Unity_x = USD_x + 179.6, Unity_y = USD_z, Unity_z = USD_y + 541.75
import math

USD_EYE = (160.10, -332.35, 59.80)
USD_TGT = (125.59, -424.38, 41.39)
USD_F   = 25.62; USD_HA = 36.0; USD_VA = 20.25
USD_ASP = 1300.0 / 741.0

UNI_EYE = (339.7, 59.8, 209.4)
UNI_TGT = (249.7, 11.8, -30.6)
UNI_VFOV = 60.0
UNI_ASP  = 1716.0 / 1410.0

ANCHORS = [
    ("天山堂",     (109.1, -546.4, 12.8)),
    ("昆仑堂图书馆", (-196.0, -658.0, 14.5)),
    ("贺兰堂",     (-47.4, -545.0, 12.2)),
    ("校史馆博物馆", (-263.8, -777.0, 6.3)),
    ("闻韶楼",     (496.8, -915.1, 8.0)),
    ("数理核学组团", (-824.6, -645.6, 14.0)),
]

def sub(a, b): return (a[0]-b[0], a[1]-b[1], a[2]-b[2])
def dot(a, b): return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def norm(a):
    l = math.sqrt(dot(a, a)); return (a[0]/l, a[1]/l, a[2]/l)

def basis_zup(eye, tgt, up_world=(0, 0, 1)):
    f = norm(sub(tgt, eye))
    r = norm(cross(f, up_world))
    u = cross(r, f)
    return f, r, u

def basis_yup(eye, tgt, up_world=(0, 1, 0)):
    f = norm(sub(tgt, eye))
    r = norm(cross(up_world, f))   # 左手系：right = up x fwd
    u = cross(f, r)
    return f, r, u

def project(P, eye, f, r, u, hfov_deg, vfov_deg, aspect):
    v = sub(P, eye)
    df, dr, du = dot(v, f), dot(v, r), dot(v, u)
    if df <= 0:
        return None
    az = math.degrees(math.atan2(dr, df))
    el = math.degrees(math.atan2(du, df))
    th, tv = math.tan(math.radians(hfov_deg) / 2), math.tan(math.radians(vfov_deg) / 2)
    x = 0.5 + math.tan(math.radians(az)) / (2 * th)
    y = 0.5 - math.tan(math.radians(el)) / (2 * tv)
    return az, el, x, y, math.sqrt(dot(v, v))

usd_h = 2 * math.degrees(math.atan(USD_HA / (2 * USD_F)))
usd_v = 2 * math.degrees(math.atan(USD_VA / (2 * USD_F)))
uni_h = 2 * math.degrees(math.atan(math.tan(math.radians(UNI_VFOV) / 2) * UNI_ASP))
print("USD hFOV=%.2f vFOV=%.2f (aperture aspect %.3f, viewport %.3f)" % (usd_h, usd_v, USD_HA / USD_VA, USD_ASP))
print("UNI hFOV=%.2f vFOV=%.2f aspect %.3f" % (uni_h, UNI_VFOV, UNI_ASP))

fb, rb, ub = basis_zup(USD_EYE, USD_TGT)
fu, ru, uu = basis_yup(UNI_EYE, UNI_TGT)
print("USD fwd=(%.3f,%.3f,%.3f) right=(%.3f,%.3f,%.3f)" % (*fb, *rb))
print("UNI fwd=(%.3f,%.3f,%.3f) right=(%.3f,%.3f,%.3f)" % (*fu, *ru))
print()
print("%-14s %8s %8s | %6s %6s | %6s %6s | %5s" % ("anchor", "dist", "dist_u", "az_USD", "az_UNI", "px_USD", "px_UNI", "dx%"))
for name, P in ANCHORS:
    pu = (P[0] + 179.6, P[2], P[1] + 541.75)
    a = project(P, USD_EYE, fb, rb, ub, usd_h, usd_v, USD_ASP)
    b = project(pu, UNI_EYE, fu, ru, uu, uni_h, UNI_VFOV, UNI_ASP)
    if not a or not b:
        print("%-14s  (behind camera)" % name); continue
    print("%-14s %8.1f %8.1f | %6.2f %6.2f | %6.3f %6.3f | %+5.1f"
          % (name, a[4], b[4], a[0], b[0], a[2], b[2], (b[2] - a[2]) * 100))
