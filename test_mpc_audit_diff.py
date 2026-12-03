# -*- coding: utf-8 -*-
"""test_mpc_audit_diff.py -- 打印两尾部 AST 差异"""
import ast
from pathlib import Path

root = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')


def tail_of(fn):
    for i, stmt in enumerate(fn.body):
        if isinstance(stmt, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == 'body_mass' for t in stmt.targets):
            return fn.body[i:]
    return None


base_tree = ast.parse((root / 'teleop_m1.py').read_text(encoding='utf-8'))
mpc_tree = ast.parse((root / 'mpc_graph_1p4.py').read_text(encoding='utf-8'))
base_apply = next(n for n in next(n for n in base_tree.body
                                  if isinstance(n, ast.ClassDef) and n.name == 'FlightController').body
                  if isinstance(n, ast.FunctionDef) and n.name == 'apply')
mpc_apply = next(n for n in next(n for n in mpc_tree.body
                                 if isinstance(n, ast.ClassDef) and n.name == 'MpcGraphController').body
                 if isinstance(n, ast.FunctionDef) and n.name == 'apply')
base_tail = tail_of(base_apply)
mpc_tail = tail_of(mpc_apply)
base_filtered = [s for s in base_tail if not (
    isinstance(s, ast.Assign)
    and isinstance(s.value, ast.BinOp) and isinstance(s.value.op, ast.Add)
    and isinstance(s.value.right, ast.Call)
    and isinstance(s.value.right.func, ast.Attribute) and s.value.right.func.attr == 'cross')]

import difflib
a = ast.dump(ast.Module(body=base_filtered, type_ignores=[]), include_attributes=False).split(',')
b = ast.dump(ast.Module(body=mpc_tail, type_ignores=[]), include_attributes=False).split(',')
for line in difflib.unified_diff(a, b, lineterm='', n=1):
    if line.startswith(('+', '-')) and not line.startswith(('+++', '---')):
        print(line[:200])
