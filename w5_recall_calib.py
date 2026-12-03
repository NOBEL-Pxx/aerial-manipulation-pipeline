# -*- coding: utf-8 -*-
"""w5_recall_calib.py -- 用同一套召回代码跑 E1 种子语料，标定计数口径"""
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

for seed in (1106,):
    folder = E2 / ('seed_%d' % seed)
    post = torch.load(folder / 'q_response.pt').double()  # [N,8,28,1]
    long_z = np.load(folder / 'long_steps.npz')
    long_post = torch.from_numpy(long_z['post'].astype(np.float64))
    long_fact = torch.from_numpy(long_z['factual'].astype(np.float64))
    xs = ((post - post.mean(dim=(0, 1), keepdim=True))
          / post.std(dim=(0, 1), keepdim=True).clamp(min=1e-9))
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        xs, channel_names=CH, lmbda_law=0.10, integrator_prior=True)
    delta = long_post - long_fact
    R0l, R1l, G0l, G1l = estimate_corpus_base_matrices_control(
        ((delta - delta.mean(dim=(0, 1), keepdim=True))
         / delta.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)).unsqueeze(-1),
        channel_names=CH, lmbda_law=0.10, integrator_prior=True)
    b0 = pair_recall(G0.numpy(), BLOCKS_G0)
    b1 = pair_recall(G1l.numpy(), BLOCKS_G1)
    ba = pair_recall(G1l.numpy(), ALSO_G1)
    print('E1 seed %d: G0=%s G1=%s arm=%s total=%d/8' % (seed, b0, b1, ba, b0[0]+b1[0]+ba[0]))
    print('G0 detail:', b0[2])
    print('G1 detail:', b1[2])
    print('arm detail:', ba[2])
