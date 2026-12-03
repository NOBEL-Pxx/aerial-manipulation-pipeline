import numpy as np
import p10_audit as p

s = p._sim("C", "fast_arm", duration=0.1, arm_mass_kg=0.55,
           joint_freq_hz=2.0, phase=4.19, ref_mode="original")
for i in range(3):
    r = s["_log"][i]
    a = p.AUDIT[i]
    R = a["R"]
    xf = a["xfrc"][a["base_id"]]
    f_act = np.asarray(r["thrust_actual"], float)
    wb = np.asarray(p.A @ f_act, float).reshape(4)
    f_body = np.array([0.0, 0.0, wb[0]])
    m_body = np.array([0.0, 0.0, wb[3]])
    print("step", i, "t", r["t"])
    print("f_act", f_act, "sum", wb[0], "Mz", wb[3])
    print("xf force", xf[:3], "R f_body", R @ f_body, "err", xf[:3] - R @ f_body)
    print("xf torque", xf[3:], "R m_body", R @ m_body, "errR", xf[3:] - R @ m_body,
          "errB", xf[3:] - m_body)
    print("f_des", r["mix_des"][0], "m_des", r["mix_des"][1:])
