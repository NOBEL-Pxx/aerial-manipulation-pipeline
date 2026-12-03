import math

EYE = (339.7, 59.8, 209.4)
TGT = (249.7, 11.8, -30.6)
CX, CY, CZ = 288.7, 12.8, -4.6
SX, SY, SZ = 109.2, 25.6, 93.0
ASPECT = 1716 / 978

def sub(a, b): return (a[0]-b[0], a[1]-b[1], a[2]-b[2])
def dot(a, b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def norm(a):
    l = math.sqrt(dot(a, a)); return (a[0]/l, a[1]/l, a[2]/l)

F = norm(sub(TGT, EYE)); R = norm(cross((0, 1, 0), F)); U = cross(F, R)
corners = [(CX+dx*SX/2, CY+dy*SY/2, CZ+dz*SZ/2)
           for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)]

def span(hfov, vfov):
    th = math.tan(math.radians(hfov) / 2)
    tv = math.tan(math.radians(vfov) / 2)
    xs, azs = [], []
    for P in corners:
        v = sub(P, EYE)
        df, dr, du = dot(v, F), dot(v, R), dot(v, U)
        xs.append(0.5 + (dr/df) / (2*th))
        azs.append(math.degrees(math.atan2(dr, df)))
    return min(xs), max(xs), (max(xs)-min(xs)), (max(azs)-min(azs))

def hfrom(v): return 2 * math.degrees(math.atan(math.tan(math.radians(v)/2) * ASPECT))
def vfrom(h): return 2 * math.degrees(math.atan(math.tan(math.radians(h)/2) / ASPECT))

cases = [
    ("A 假设 vFOV=43.13 (gateFit=Vertical)", hfrom(43.13), 43.13),
    ("B 假设 fieldOfView 被当成水平 43.13", 43.13, vfrom(43.13)),
    ("C 旧版水平锁定 55", 55.0, vfrom(55.0)),
    ("D Isaac 侧 hFOV=70.19 (aperture 主导)", 70.19, vfrom(70.19)),
]
for label, hf, vf in cases:
    x0, x1, w, az = span(hf, vf)
    print("%-38s hFOV=%5.2f vFOV=%5.2f | x %.1f%%->%.1f%%  w=%.1f%% = %.0fpx | az span=%.1f"
          % (label, hf, vf, x0*100, x1*100, w*100, w*1716, az))

print()
print("实测 px30_campus.png: L 形 375..1110 => 735 px (42.8%), az 期望 27 度上下")
