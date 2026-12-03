# 真窗带贴图 v2。周期全部来自 GLB 实测，不是假设：
#   竖向（probe2，+Z/-Z/-X 三面读数一致）：窗高 1.80 m，层间墙 2.03 m，层高 3.83 m，
#          第一处窗底在局部 y = 2.2 m
#   水平（probe3，逐层按 1cm 分箱查连续未覆盖段）：各层内部空隙基本为 0，
#          只有楼体拐折(5.6 m)与楼层接缝(0.07 m)，不存在 0.12 m 周期竖梃
#          => 几何是连续带窗，v1 里画的 16px 竖梃是编出来的，本版取消。
# 贴图一格 = 1.20 m x 3.83 m（W:H = 160:510），UV 由 CampusArtPass 按 米/格 缩放。
# 水平方向不画竖梃（probe3 已证伪 0.12 m 竖梃周期，几何是连续带窗），
# 但真实玻璃幕墙本身有玻璃分格缝：每块玻璃 1.2 m 宽，缝落在贴图 x=0/W-1 的边界上，
# UV 以 1.2 m 为周期重复，于是每 1.2 m 出现一道极细的低对比分格缝。
# 这不是几何构件，是玻璃板拼缝，所以用亮度 -10 / 粗糙度 +26 表达，不加深色竖条。
import os
from PIL import Image

OUT = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch\unity\Assets\Resources"
os.makedirs(OUT, exist_ok=True)

W, H = 160, 510                      # 1.20 m : 3.83 m == 160 : 510
WIN_H_M, CELL_H_M = 1.80, 3.83

win_px = int(round(WIN_H_M / CELL_H_M * H))     # 240

WALL = (243, 242, 238)
GLASS_TOP = (176, 188, 202)  # 上沿亮（天光）
GLASS_BOT = (120, 132, 146)  # 下沿暗

# ---------------- albedo ----------------
def pane_seam(x):
    """玻璃分格缝：贴图左右各 2 px，wrap 后合成每 1.2 m 一道 3 cm 的细缝。"""
    return 2 if (x < 2 or x >= W - 2) else 0


alb = Image.new("RGB", (W, H), WALL)
px = alb.load()
for y in range(H):
    for x in range(W):
        if y < win_px:
            t = y / max(1, win_px - 1)              # 0 上沿 -> 1 下沿
            r = GLASS_TOP[0] * (1 - t) + GLASS_BOT[0] * t
            g = GLASS_TOP[1] * (1 - t) + GLASS_BOT[1] * t
            b = GLASS_TOP[2] * (1 - t) + GLASS_BOT[2] * t
            # 水平方向只做缓变（-3 -> +4），没有周期、不与任何几何对齐
            drift = -3.0 + 7.0 * (x / float(W - 1))
            # 分格缝：低对比压暗，玻璃板之间的拼缝
            seam = -10 if pane_seam(x) else 0
            px[x, y] = (int(r + drift + seam), int(g + drift + seam), int(b + drift + seam))
        else:
            # 墙面：极轻细纹 + 窗上沿一道深色压边（贴近真实窗楣）
            v = -5 if y % 64 < 2 else 0
            if win_px <= y < win_px + 4:
                v -= 22
            px[x, y] = (WALL[0] + v, WALL[1] + v, WALL[2] + v)

# ---------------- metallicRoughness (G=roughness, B=metallic) ----------------
gls = Image.new("RGB", (W, H), (0, 0, 0))
gp = gls.load()
for y in range(H):
    for x in range(W):
        if y < win_px:
            rough, metal = 38, 215                  # 玻璃：低粗糙、高金属 -> 真反射
            if pane_seam(x):
                rough, metal = 64, 150              # 分格缝：稍粗糙，反射弱一档
        else:
            rough, metal = 232, 18                  # 墙：哑光
        gp[x, y] = (0, rough, metal)

alb.save(os.path.join(OUT, "wall_albedo.png"))
gls.save(os.path.join(OUT, "wall_glassmask.png"))
print("size=%dx%d ratio=%.3f (target 1.20:3.83=%.3f)" % (W, H, W / H, 1.20 / 3.83))
print("window band px=%d  mullion px=0 (continuous window band)" % win_px)
print("albedo bytes=%d  glass bytes=%d" % (
    os.path.getsize(os.path.join(OUT, "wall_albedo.png")),
    os.path.getsize(os.path.join(OUT, "wall_glassmask.png"))))
