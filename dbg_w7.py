import numpy as np, json, os, sys
BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = os.path.join(BASE, "results", "causal_yaw90_e2")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, BASE); sys.path.insert(0, CORE)
from module2_control import estimate_corpus_base_matrices_control
CH = ["joint_pan","joint_lift","joint_elbow","joint_wrist_flex","joint_wrist_roll","joint_gripper",
      "pos_x","pos_y","pos_z","vel_x","vel_y","vel_z","roll","pitch","yaw",
      "rate_x","rate_y","rate_z","com_x","com_y","com_z","torque_x","torque_y","torque_z",
      "rotor_0","rotor_1","rotor_2","rotor_3"]
BODY=[6,7,8,9,10,11,12,13,14,15,16,17]
# B 计算（训练配置 0-39，两 seed 平均）
B_all=[]
for s in (1106,1107):
    z=np.load(os.path.join(E2,"seed_%d"%s,"long_steps.npz"))
    delta=z["post"]-z["factual"]; m=z["metadata"]
    sel=np.isin(m[:,0],list(range(40)))
    dmu=delta[sel].mean(axis=(0,1),keepdims=True); dsd=delta[sel].std(axis=(0,1),keepdims=True).clip(1e-9)
    xs=(delta[sel]-dmu)/dsd
    cmd=z["applied_target"][sel]-z["factual_applied_target"][sel]
    du60=np.diff(np.concatenate([np.zeros((cmd.shape[0],1,6)),cmd],axis=1),axis=1)[:,:59]/dsd[0,0,:6]
    dxx=xs[:,1:]-xs[:,:-1]
    B_all.append(np.linalg.lstsq(du60.reshape(-1,6),dxx.reshape(-1,28),rcond=None)[0])
B=np.mean(B_all,axis=0)
print("B 幅度: max=%.3f 每行范数=%s" % (abs(B).max(), [round(float(np.linalg.norm(B[j])),2) for j in range(6)]))
# 单一窗口试算
z=np.load(os.path.join(E2,"seed_1108","long_steps.npz"))
schema=json.load(open(os.path.join(E2,"seed_1108","schema.json"),encoding="utf-8"))
i=0; m=int(z["metadata"][i,0])
ctx=np.array([1.,*schema["conditions"][m]["target"][:5],schema["conditions"][m]["height"]])
# 逐配置辨识 A_r 训练集回归系数（简化：直接池化训练集 A_r）
delta=z["post"]-z["factual"]; sel=np.isin(z["metadata"][:,0],list(range(40)))
dmu=delta[sel].mean(axis=(0,1),keepdims=True); dsd=delta[sel].std(axis=(0,1),keepdims=True).clip(1e-9)
R0,R1,G0,G1=estimate_corpus_base_matrices_control(
    __import__("torch").from_numpy(((delta[sel]-dmu)/dsd).astype(np.float64)).unsqueeze(-1),
    channel_names=CH,lmbda_law=0.05,integrator_prior=True)
V0=np.eye(28)-G0.numpy(); U0=np.linalg.inv(V0); A_r=(-(-G1.numpy()))@U0
print("池化 A_r 谱半径=%.3f" % abs(np.linalg.eigvals(A_r)).max())
# 状态 std（X0 而非 delta）
X0=z["factual"][i,0]; sd_state=z["factual"][:,:,:].std(axis=(0,1))
print("状态 sd[:6]=%s  sd[rate]=%s" % ([round(float(v),3) for v in sd_state[:6]], [round(float(v),3) for v in sd_state[15:18]]))
u=z["applied_target"][i,:8]; du=np.diff(np.concatenate([np.zeros((1,6)),u],axis=0),axis=0)
print("du 幅度 max=%.3f" % abs(du).max())
out=np.zeros((8,28))
for k in range(8):
    e=du[k]/sd_state[:6]
    imp=np.zeros((8-k,28)); row=B.T@e
    for l in range(8-k):
        imp[l]=row; row=row@A_r
    out[k:]+=imp*sd_state
print("因果先验 y 幅度: max=%.4g" % abs(out[:,BODY]).max())
