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
applied = torch.from_numpy(z["applied_target"].astype(np.float64)); fa = torch.from_numpy(z["factual_applied_target"].astype(np.float64))
meta = z["metadata"]; delta = post - fact
tr = meta[:,0] < 40
mu = delta[tr].mean(dim=(0,1),keepdim=True); sd = delta[tr].std(dim=(0,1),keepdim=True).clamp(min=1e-9)
R0,R1,G0,G1 = estimate_corpus_base_matrices_control(((delta[tr]-mu)/sd).unsqueeze(-1), channel_names=CH, lmbda_law=0.05, integrator_prior=True)
V0 = torch.eye(28,dtype=torch.float64)-G0; U0 = torch.linalg.inv(V0); A = -U0@(-G1)
ev = torch.linalg.eigvals(A).abs()
print("A 谱半径 = %.3f  (最大 |λ|)" % ev.max().item())
i = np.flatnonzero(~tr)[0]; j = int(meta[i,1])
du = np.diff(np.concatenate([np.zeros((1,6)), (applied[i]-fa[i]).numpy()],axis=0),axis=0)
imp = torch.zeros((60,28),dtype=torch.float64); col = U0[:,j].clone()
for l in range(60): imp[l]=col; col = A@col
pred = np.zeros((60,28))
for k in range(60):
    if abs(du[k,j])>1e-12: pred[k:] += (imp[:60-k]*(du[k,j]/sd[0,0,j].item())).numpy()
pred = pred*sd[0,0].numpy(); truth = delta[i].numpy()
for name,ch in (("pos_x",6),("roll",12),("rate_y",16)):
    p,t = pred[:,ch], truth[:,ch]
    print("%-8s 真值RMS=%.3e  预测RMS=%.3e  相关=%.3f  真值峰值=%.3e 预测峰值=%.3e" %
          (name, t.std(), p.std(), float(np.corrcoef(p,t)[0,1]), abs(t).max(), abs(p).max()))
