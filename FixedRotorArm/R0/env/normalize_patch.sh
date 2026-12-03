#!/usr/bin/env bash
python3 - <<'PY'
p = "/root/am-planner/src/plan/traj_opt/include/neural_network/workspace_model.h"
b = open(p, "rb").read().replace(b"\r\n", b"\n")
open(p, "wb").write(b)
PY
