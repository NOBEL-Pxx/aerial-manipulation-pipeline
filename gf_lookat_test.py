from pxr import Gf
import math

eye = Gf.Vec3d(70, -60, 35)
target = Gf.Vec3d(0, -250, 10)
up = Gf.Vec3d(0, 0, 1)

m = Gf.Matrix4d(1).SetLookAt(eye, target, up)
print("=== SetLookAt result ===")
print(m)
print()
print("ExtractTranslation :", m.ExtractTranslation())
print("m[0][2], m[1][2], m[2][2] :", m[0][2], m[1][2], m[2][2])
print("m[2][0], m[2][1], m[2][2] :", m[2][0], m[2][1], m[2][2])

def label(name, mat):
    tr = Gf.Vec3d(mat.ExtractTranslation())
    # try both third-column and third-row as the -Z axis
    col = Gf.Vec3d(mat[0][2], mat[1][2], mat[2][2]).GetNormalized()
    row = Gf.Vec3d(mat[2][0], mat[2][1], mat[2][2]).GetNormalized()
    to_t = (target - eye).GetNormalized()
    ang_col = math.degrees(math.acos(max(-1, min(1, Gf.Dot(-col, to_t)))))
    ang_row = math.degrees(math.acos(max(-1, min(1, Gf.Dot(-row, to_t)))))
    print(f"{name}: translation={tr}  err(-col)={ang_col:.2f}deg  err(-row)={ang_row:.2f}deg")

label("as-is       ", m)
label("as-inverted ", m.GetInverse())
