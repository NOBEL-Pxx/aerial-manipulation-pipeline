# 用统一后的镜头参数（vFOV 43.13 / aspect 1.755）把 4 锚点画到 px29，核对投影是否落在对应楼上。
import math, os
from PIL import Image, ImageDraw

DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"
UNI_EYE = (339.7, 59.8, 209.4); UNI_TGT = (249.7, 11.8, -30.6)
UNI_VFOV = 43.13

ANCHORS = [("Tianshan", (109.1,-546.4,12.8)) , ("Kunlun-Lib", (-196.0,-658.0,14.5)),
           ("Helan", (-47.4,-545.0,12.2)), ("Museum", (-263.8,-777.0,6.3))]

def sub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def dot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def cross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def norm(a):
    l=math.sqrt(dot(a,a)); return (a[0]/l,a[1]/l,a[2]/l)

def draw(src, dst):
    f=norm(sub(UNI_TGT,UNI_EYE)); r=norm(cross((0,1,0),f)); u=cross(f,r)
    im=Image.open(src).convert("RGB"); W,H=im.size
    hf=2*math.degrees(math.atan(math.tan(math.radians(UNI_VFOV)/2)*(W/H)))
    d=ImageDraw.Draw(im)
    for name,P in ANCHORS:
        Pu=(P[0]+179.6, P[2], P[1]+541.75)
        v=sub(Pu,UNI_EYE); df,dr,du=dot(v,f),dot(v,r),dot(v,u)
        az=math.degrees(math.atan2(dr,df)); el=math.degrees(math.atan2(du,df))
        x=0.5+math.tan(math.radians(az))/(2*math.tan(math.radians(hf)/2))
        y=0.5-math.tan(math.radians(el))/(2*math.tan(math.radians(UNI_VFOV)/2))
        px,py=x*W,y*H
        d.ellipse([px-10,py-10,px+10,py+10], outline=(255,40,40), width=3)
        d.text((px+13,py-6), "%s %.0f%%" % (name, x*100), fill=(255,240,80))
        print("%-12s x=%.2f%% y=%.2f%% lumpx=%.0f,%.0f" % (name, x*100, y*100, px, py))
    im.save(dst); print("saved", dst, im.size, "hFOV=%.2f" % hf)

draw(os.path.join(DIR,"px29_campus.png"), os.path.join(DIR,"anchor_unity29.png"))
