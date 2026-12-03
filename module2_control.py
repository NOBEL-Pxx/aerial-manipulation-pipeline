# -*- coding: utf-8 -*-
"""module2_control.py -- CausalPhi module2 的控制域变体（C 号适配）

与上游的差异（全部为控制域数据所需，上游文件未改动）：
  1. 无时间差分、无共模投影：干预语料本身就是"创新"，且没有视频域的
     静态/动态背景混杂槽位（上游把后 6 槽当背景，恰好删掉我们的力矩/桨通道）
  2. 相位先导序 -> 领域动力学序（tier 掩码）：
     关节(0) < CoM(1) < 力矩(2) < 桨(3) < 角速度(4) < 姿态(5) < 速度(6) < 位置(7)
     即"命令/快状态在前、慢状态在后"的已知物理序，替代从相关性学出来的先导序
  3. 跨步 G1 不再被 active_intra 过度门控（物理链就在跨步）

上游引用：_clean_sparse_graph 直接 import（未改动）。
"""
import torch

from module2_chrono_inspre import _clean_sparse_graph  # 上游未改动

# 通道名 -> 领域层（与 seed schema 顺序一致）
TIER_OF = {
    "joint_pan": 0, "joint_lift": 0, "joint_elbow": 0,
    "joint_wrist_flex": 0, "joint_wrist_roll": 0, "joint_gripper": 0,
    "com_x": 1, "com_y": 1, "com_z": 1,
    "torque_x": 2, "torque_y": 2, "torque_z": 2,
    "rotor_0": 3, "rotor_1": 3, "rotor_2": 3, "rotor_3": 3,
    "rate_x": 4, "rate_y": 4, "rate_z": 4,
    "roll": 5, "pitch": 5, "yaw": 5,
    "vel_x": 6, "vel_y": 6, "vel_z": 6,
    "pos_x": 7, "pos_y": 7, "pos_z": 7,
}


def domain_tiers(channel_names):
    return torch.tensor([TIER_OF.get(c, 8) for c in channel_names], dtype=torch.float64)


@torch.no_grad()
def estimate_corpus_base_matrices_control(
    q_corpus: torch.Tensor,          # [N, T, M, d] 已标准化
    channel_names,
    lmbda_law: float = 0.10,
    integrator_prior: bool = False,  # 注入先验已知的积分骨架（状态空间结构，非待发现答案）
):
    """控制域变体：领域序 + 无差分/无共模，两步块 Cholesky 机制与上游一致。
    integrator_prior=True 时把积分环节 rate->attitude、vel->pos 以 dt 权重显式加入 G1：
    两步块辨识对 lag-1 权重 ~dt 的积分边恒归零（效应被折叠进同帧捷径），
    这是辨识结构缺口；积分骨架是状态空间的先验已知结构，不是因果发现的目标。"""
    N, T, M, d = q_corpus.shape
    device = q_corpus.device
    dtype = q_corpus.dtype
    I_M = torch.eye(M, device=device, dtype=dtype)

    xi = q_corpus                            # 已经是"创新"（干预响应），不差分
    tau_all = domain_tiers(channel_names).to(device)
    perm = torch.argsort(tau_all, descending=False)     # 早层在前
    inv_perm = torch.argsort(perm)
    mask_intra = (tau_all.unsqueeze(1) < tau_all.unsqueeze(0)).to(dtype)  # 早层 -> 晚层

    xi_ordered = xi[:, :, perm, :]
    Z_prev = xi_ordered[:, :-1, :, :].permute(0, 1, 3, 2).reshape(-1, M)
    Z_curr = xi_ordered[:, 1:, :, :].permute(0, 1, 3, 2).reshape(-1, M)
    Z_2step = torch.cat([Z_prev, Z_curr], dim=1)

    K = float(Z_2step.shape[0])
    Cov_64 = (Z_2step.T @ Z_2step) / max(1.0, K)
    Cov_64 = Cov_64 + 1e-4 * torch.eye(2 * M, device=device, dtype=dtype)
    L_64 = torch.linalg.cholesky(Cov_64)
    R_64 = L_64.T
    diag_R64 = torch.diag(R_64)
    V_64 = torch.linalg.inv(R_64) * diag_R64.unsqueeze(0)

    V0_ord = V_64[M:, M:]
    G0_ord = (I_M - V0_ord) * torch.triu(torch.ones((M, M), device=device, dtype=dtype), diagonal=1)
    G1_ord = -V_64[:M, M:]

    G0_raw = G0_ord[inv_perm][:, inv_perm] * mask_intra
    G1_raw = G1_ord[inv_perm][:, inv_perm]                 # 跨步不掩

    G_bar0 = _clean_sparse_graph(G0_raw, max_out_edges_per_node=3, max_row_l1=0.95,
                                 min_edge_thresh=lmbda_law)
    active_inter_src = (G_bar0.abs().sum(dim=1) > 0.20).to(dtype).unsqueeze(1)
    G_bar1 = _clean_sparse_graph(G1_raw * active_inter_src, max_out_edges_per_node=4,
                                 max_row_l1=0.98, min_edge_thresh=0.10)

    if integrator_prior:
        idx = {c: i for i, c in enumerate(channel_names)}
        dt = 1.0 / 60.0
        for axis in ("x", "y", "z"):
            # 积分骨架：attitude(t+1) = attitude(t) + dt·rate(t)；pos(t+1) = pos(t) + dt·vel(t)
            # 标准化后的权重 = dt · sd(源)/sd(目标)（在调用方已标准化的坐标系下）
            for r_axis, a_name in (("rate_%s" % axis, {"x": "roll", "y": "pitch", "z": "yaw"}[axis]),):
                G_bar1[idx[r_axis], idx[a_name]] = dt
            G_bar1[idx["vel_%s" % axis], idx["pos_%s" % axis]] = dt

    U_bar0 = torch.linalg.inv(I_M - G_bar0)
    R_base0 = U_bar0.clone()
    R_base1 = U_bar0 @ G_bar1 @ U_bar0
    return R_base0, R_base1, G_bar0, G_bar1
