# -*- coding: utf-8 -*-
"""run_audit_v3.py -- 审计 V3 测试语料（train/validation 沿用 V2 已审数据）"""
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
V3 = ROOT / "results" / "health_labeled_v3"
TMP = ROOT / "results" / "_audit_v3_tmp"
shutil.rmtree(TMP, ignore_errors=True)
TMP.mkdir(parents=True)
proto = json.loads((V3 / "protocol.json").read_text(encoding="utf-8"))
with open(TMP / "protocol.json", "w", encoding="utf-8") as f:
    json.dump(dict(proto, splits={"test": proto["splits"]["test"]}), f, indent=2)
subprocess.run(["cmd", "/c", "mklink", "/J", str(TMP / "test"), str(V3 / "test")],
               check=True, capture_output=True)
code = subprocess.run([sys.executable, "-X", "utf8", str(ROOT / "audit_health_corpus.py"), str(TMP)],
                      cwd=ROOT).returncode
shutil.move(TMP / "integrity.json", V3 / "integrity_v3_test.json")
shutil.rmtree(TMP, ignore_errors=True)
sys.exit(code)
