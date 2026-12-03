import numpy as np, torch, sys, os
sys.path.insert(0, r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
sys.path.insert(0, r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core")
from module2_control import estimate_corpus_base_matrices_control
CH = ["joint_pan","joint_lift","joint_elbow","joint_wrist_flex","joint_wrist_roll","joint_gripper",
      "pos_x","pos_y","pos_z","vel_x","vel_y","vel_z","roll","pitch","yaw",
      "rate_x","rate_y","rate_z","com_x","com_y","com_z","torque_x","torque_y","torque_z",
      "rotor_0","rotor_1","rotor_2","rotor_3"]
E2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\causal_yaw90_e2"
z = np.load(os.path.join(E2,"seed_1106","long_steps.npz"))
post = torch.from_numpy(z["post"].astype(np.float64)); fact = torch.from_numpy(z["factual"].astype(np.float64))
meta = z["metadata"]; delta = post - fact
tr = meta[:,0] < 40
mu = delta[tr].mean(dim=(0,1),keepdim=True); sd = delta[tr].std(dim=(0,1),keepdim=True).clamp(min=1e-9)
R0,R1,G0,G1 = estimate_corpus_base_matrices_control(((delta[tr]-mu)/sd).unsqueeze(-1), channel_names=CH, lmbda_law=0.05, integrator_prior=True)
print("各通道 sd（物理单位）:")
for c in (0,6,12,15,16,21): print("  %-12s sd=%.4e" % (CH[c], sd[0,0,c].item()))
print("G0 关节→rate 列值: pan→rate_x=%.3f wrist_flex→rate_y=%.3f elbow→rate_y=%.3f" % (
    G0[0,15].item(), G0[4,16].item(), G0[2,16].item()))
V0 = torch.eye(28,dtype=torch.float64)-G0; U0 = torch.linalg.inv(V0)
print("U0[:,0] 幅度: max=%.3f rate_x=%.3f rate_y=%.3f roll=%.3f" % (
    U0[:,0].abs().max().item(), U0[15,0].item(), U0[16,0].item(), U0[12,0].item()))
print("G1 关节→rate 值: pan→rate_x=%.3f wrist_flex→rate_y=%.3f" % (G1[0,15].item(), G1[4,16].item()))
# 一步后的响应
A = -U0@(-G1)
print("A 一步后 rate_x=%.3f rate_y=%.3f" % (A[15,0].item(), A[16,0].item()))
