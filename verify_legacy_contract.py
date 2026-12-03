# -*- coding: utf-8 -*-
"""verify_legacy_contract.py -- 复算 0.2 契约：legacy FlightController AST SHA"""
import ast
import hashlib
import json
import copy
from pathlib import Path

root = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
contract = json.loads((root / 'results' / 'causal_yaw90_e2' / 'model_contract.json').read_text(encoding='utf-8'))
controller_node = next(n for n in ast.parse((root / 'teleop_m1.py').read_text(encoding='utf-8')).body
                       if isinstance(n, ast.ClassDef) and n.name == 'FlightController')
current_ast_sha = hashlib.sha256(ast.dump(controller_node, include_attributes=False).encode()).hexdigest()


class LegacyOnly(ast.NodeTransformer):
    def visit_If(self, n):
        ref = ast.dump(ast.parse("ARGS.tool_tracking == 'geometry_velocity'", mode='eval').body)
        if ast.dump(n.test) == ref:
            return []
        return self.generic_visit(n)


specialized = LegacyOnly().visit(copy.deepcopy(controller_node))
legacy_ast_sha = hashlib.sha256(ast.dump(specialized, include_attributes=False).encode()).hexdigest()
print('current_ast_sha:', current_ast_sha)
print('legacy_ast_sha :', legacy_ast_sha)
print('contract       :', contract['controller_ast_sha256'])
print('legacy match   :', legacy_ast_sha == contract['controller_ast_sha256'])
print('expected 3f11..:', legacy_ast_sha == '3f11f4535a59b7d9f109fcbe3e178f0495fdf365012e5f4b42c94510c2c6d9e5')
print('expected 473b..:', current_ast_sha == '473b7005169bee78a0959a91c03f37d0043927260d5c9276a63815daf66e5162')
