# -*- coding: utf-8 -*-
"""test_mpc_audit.py -- 离线验证 MpcGraphController.apply 尾部与基类逐节点一致"""
import sys
from pathlib import Path

root = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(root))

from mpc_graph_1p4 import audit_apply_tail  # noqa: E402  (导入无副作用)

print('audit tail verbatim:', audit_apply_tail(root / 'teleop_m1.py', root / 'mpc_graph_1p4.py'))
