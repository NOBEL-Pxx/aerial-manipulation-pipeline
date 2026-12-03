"""P14.4: bounded check of mature public baselines.  No candidate is run.

The strict outer interval already returned C, so this stage is optional and
budget-limited by the user's stop rule.  The purpose here is to record why the
available public implementations are not a drop-in witness search for this
frozen model, rather than to dress up D_hybrid as a strong baseline.
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"

payload = {
    "stage": "P14.4",
    "certified": False,
    "px4_native_baseline": False,
    "status": "NOT_RUN_BUDGET_STOP",
    "budget": {
        "simulation_evaluations": 0,
        "wall_time_s": 0.0,
        "new_controllers": 0,
        "reason": "P14.2 already gives a sound necessary condition that cannot exclude the task; the stop rule forbids another small-scale scan under the same assumptions.",
    },
    "baselines_checked": [
        {
            "name": "OCS2 mobile-manipulator MPC",
            "url": "https://leggedrobotics.github.io/ocs2/robotic_examples.html",
            "public": True,
            "model_match": "6-DOF arm + 2-D/3-D base; the published example is kinematic (joint velocities), not a free-flyer with first-order rotor thrust and unilateral wall contact.",
            "reproducible_here": False,
            "reason": "ROS/catkin/Ubuntu-oriented C++ stack; the frozen model uses MuJoCo contact, rotor lag, and a 4.2 s hard task.  No drop-in model file or contact-mode schedule is supplied for this task.",
        },
        {
            "name": "Crocoddyl multi-contact optimal control",
            "url": "https://gepettoweb.laas.fr/doc/loco-3d/crocoddyl/master/doxygen-html/",
            "public": True,
            "model_match": "floating-base multi-contact DDP/FDDP; strong for contact-sequence optimization, but the contact sequence and friction-cone handling would have to be authored for this wall task.",
            "reproducible_here": False,
            "reason": "Crocoddyl requires Pinocchio/URDF and a defined contact schedule; the frozen MuJoCo model is not directly a Crocoddyl action model, and no public example matches a rotor-lag free-flyer plus a single wall.",
        },
        {
            "name": "MuJoCo whole-body iLQR MPC",
            "url": "https://arxiv.org/pdf/2503.04613v2.pdf",
            "public": True,
            "model_match": "MuJoCo dynamics + finite-difference derivatives + iLQR; closest engine match, but the published baseline is for legged robots and uses a short horizon, not a 4.2 s hard-constraint contact/retreat task.",
            "reproducible_here": False,
            "reason": "Would require a new task-specific cost/constraint implementation and a full contact-aware rollout; that is a new controller, not a reproduction of a published baseline.",
        },
    ],
    "D_hybrid": {
        "is_strong_baseline": False,
        "reason": "P13.4/P13.6 already classified D_hybrid as an in-house hybrid, not a mature contact-aware NMPC; it must not be relabeled.",
    },
    "result": {
        "witness_found": False,
        "NO_WITNESS_FOUND": True,
        "scope": "No mature baseline was executed; the P13 finite candidate replay remains the only no-witness evidence.",
        "not_a_claim": "This does not prove that no mature baseline could find a witness; it records that none was reproduced under the P14 budget.",
    },
    "conclusion": "NO_BASELINE_REPRODUCED; C_BOUND_INCONCLUSIVE is unchanged.",
}
(REPORTS / "P14_4_BASELINE.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
(REPORTS / "P14_4_BASELINE.md").write_text("""# P14.4 成熟基线核查（预算内，不运行）

P14.2 已经给出不能排除任务的严格必要条件，因此按用户的停止规则不再启动新的小规模扫描。本节只核查公开实现，不把 `D_hybrid` 冒充强基线。

| 基线 | 公开 | 与本冻结模型的匹配 | 本轮是否复现 |
|---|---|---|---|
| OCS2 mobile-manipulator MPC | 是 | 6-DOF 臂 + 2D/3D 基座，公开例子是运动学速度控制，不含旋翼一阶滞后和单侧墙接触 | 否 |
| Crocoddyl multi-contact OC | 是 | 浮基多接触 DDP/FDDP，接触序列与摩擦锥需为本任务重写 | 否 |
| MuJoCo whole-body iLQR MPC | 是 | 引擎最接近，但公开基线是腿足短时域，不是 4.2 s 硬约束接触/撤离任务 | 否 |

结论：`NOT_RUN_BUDGET_STOP`，`simulation_evaluations=0`，`new_controllers=0`。没有成熟基线被复现，因此不能声称成熟基线也找不到见证；P13 的有限候选回放仍是唯一的 `NO_WITNESS_FOUND` 证据，且其范围有限。
""", encoding="utf-8")
print(json.dumps({"status": payload["status"], "witness": False}, indent=2))
