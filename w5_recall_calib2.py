# -*- coding: utf-8 -*-
"""w5_recall_calib2.py -- 用 E1 同款配方标定计数口径：long60 Δ 标准化 + 积分先验 + lmbda 0.05，G0/G1 同一估计"""
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
E2 = ROOT / 'results' / 'causal_yaw90_e2'
CORE = Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core')
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CORE))

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402
from w5_recall import CH, BLOCKS_G0, BLOCKS_G1, ALSO_G1, pair_recall  # noqa: E402


def analyze_long(folder):
    z = np.load(folder / 'long_steps.npz')
    post = torch.from_numpy(z['post'].astype(np.float64))
    fact = torch.from_numpy(z['factual'].astype(np.float64))
    delta = post - fact
    xs = ((delta - delta.mean(dim=(0, 1), keepdim=True))
          / delta.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)).unsqueeze(-1)
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        xs, channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    b0 = pair_recall(G0.numpy(), BLOCKS_G0)
    b1 = pair_recall(G1.numpy(), BLOCKS_G1)
    ba = pair_recall(G1.numpy(), ALSO_G1)
    return b0, b1, ba, G0, G1


for seed in (1106, 1107, 1108):
    b0, b1, ba, G0, G1 = analyze_long(E2 / ('seed_%d' % seed))
    print('E1 seed %d long60 Δ+prior lmbda .05: G0=%s G1=%s arm=%s total=%d/8' % (
        seed, (b0[0], b0[1]), (b1[0], b1[1]), (ba[0], ba[1]), b0[0] + b1[0] + ba[0]))
    print('   G0 detail:', ['%.3f' % x for x in b0[2]], 'G1 detail:', ['%.3f' % x for x in b1[2]])
