import numpy as np, torch
E2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\causal_yaw90_e2"
z = np.load(E2 + r"\seed_1106\long_steps.npz")
post = z["post"]  # [600,60,28]
rot = post[:, :, 24:28]  # 桨通道
print("桨推力统计: mean=%.3f min=%.3f max=%.3f" % (rot.mean(), rot.min(), rot.max()))
print("每窗最大桨推力: min=%.3f p25=%.3f p50=%.3f p75=%.3f max=%.3f" % tuple(
    np.percentile(rot.max(axis=(1,2)), [0,25,50,75,100])))
# 短期窗语料
q = torch.load(E2 + r"\seed_1106\q_corpus.pt").numpy()
r2 = q[:, :, 24:28]
print("短窗桨: mean=%.3f min=%.3f max=%.3f" % (r2.mean(), r2.min(), r2.max()))
torque = post[:, :, 21:24]
print("力矩通道: mean=%.4f min=%.4f max=%.4f" % (torque.mean(), torque.min(), torque.max()))
