import io
import os

P = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115\RESULT.md"
MARKER = "## 口径修正：0.2502 m 的帧号归属（2026-11-17）"

SEC = MARKER + """

**发现**：正文 §IV-A「the minimum centre-to-box distance over the whole flight is 0.2502 m at frame 1974」把两个不同来源的量绑在同一帧上。

- `collision_S2_static/clearance_runtime_barrier.json → with_barrier`：`min_dist_m = 0.2505227508544934`、`min_frame = 1974`——这是 **G 判据在指令轨迹上**的最小值及其帧。
- `collision_S2_static/physics_accept.json → P5_clearance`：`obstacle_min_center_clearance_m = 0.25018671545652893`——这是**实测机体**的最小值，**没有记录帧号**。
- 实测全程位姿序列未落盘（目录内只有 `flight.npy` 指令轨迹与 `contact_probe.json` 的 200 个接触期样本，f2205–f2407），因此无法证明实测最小也发生在 f1974。两者相差仅 0.3 mm、大概率同帧，但"大概率"不能写进论文。

**处置**：改为把两个口径并列并标注各自归属——

`the clearance bottoms out at 0.2502\\,m measured and 0.2505\\,m commanded (frame 1974)`

帧号只挂在 commanded 上；`231 frames later` 的起点仍是 f1974（指令轨迹最小、即最接近时刻）到 f2205（物理首接触），这个间隔有 `first_contact.frame = 2205` 与 `with_barrier.min_frame = 1974` 双重支撑，成立。0.8 mm 的论据（0.2510 − 0.2502）不受影响。

**编译验证**：6 页，192,207 B；P3 目检确认新句完整、未挤出页外，§IV-D 开头仍在原位置。
"""

if os.path.exists(P) and MARKER in io.open(P, encoding="utf-8").read():
    print("already appended, skip")
else:
    with io.open(P, "a", encoding="utf-8") as f:
        f.write("\n\n" + SEC)
    print("appended, size =", os.path.getsize(P))
