# -*- coding: utf-8 -*-
"""test_com_ff_audit.py -- 离线验证 com_ff_controller.apply 与基类 apply 的 AST 一致性"""
import ast
from pathlib import Path

root = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
base_tree = ast.parse((root / 'teleop_m1.py').read_text(encoding='utf-8'))
sub_tree = ast.parse((root / 'com_ff_controller.py').read_text(encoding='utf-8'))
base_cls = next(n for n in base_tree.body if isinstance(n, ast.ClassDef) and n.name == 'FlightController')
base_apply = next(n for n in base_cls.body if isinstance(n, ast.FunctionDef) and n.name == 'apply')
sub_cls = next(n for n in sub_tree.body if isinstance(n, ast.ClassDef) and n.name == 'ComFfAblationController')
sub_apply = next(n for n in sub_cls.body if isinstance(n, ast.FunctionDef) and n.name == 'apply')


class RestoreManualAndStripAdaptive(ast.NodeTransformer):
    def visit_If(self, n):
        test_dump = ast.dump(n.test)
        if "Constant(value='manual')" in test_dump:
            return self.generic_visit(n.body[0])
        if "Constant(value='adaptive')" in test_dump:
            return []
        return self.generic_visit(n)


restored = RestoreManualAndStripAdaptive().visit(sub_apply)
base_dump = ast.dump(ast.Module(body=base_apply.body, type_ignores=[]), include_attributes=False)
restored_dump = ast.dump(ast.Module(body=restored.body, type_ignores=[]), include_attributes=False)
print('audit verbatim:', base_dump == restored_dump)
if base_dump != restored_dump:
    import difflib
    for line in difflib.unified_diff(base_dump.split(','), restored_dump.split(','), lineterm=''):
        print(line[:300])
