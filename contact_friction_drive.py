"""Mixed stick/slip impulse increments and implicit gripper-drive mobility."""

import numpy as np

from contact_impulse_step import solve_unilateral
from contact_local_dynamics import skew


def build(calibration, include_drive, full_drive=False):
    system = calibration["impulse_system"]
    g = system["generalized"]
    null = calibration["readings"][1]
    dt = calibration["dt"]
    mass = np.array(g["robot_mass"])
    obj = np.asarray(g["object_mobility"])
    robot_rows = list(g["robot_rows"])
    object_rows = list(g["object_rows"])
    p0 = np.asarray(system["null_force_N"])*dt
    n = len(p0)
    if abs(null["drive"]["pd_from_post_state_Nm"]) >= null["drive"]["effort_limit_Nm"]:
        raise ValueError("Calibrated gripper drive is saturated")
    drive = null["drive"]
    joint = mass.shape[0]-len(calibration["trial"]["touch"]["joint_pos"])+drive["joint_index"]
    damping = drive["damping_Nms_rad"] + dt*drive["stiffness_Nm_rad"]
    if full_drive:
        full = null["full_balance"]
        gain = np.asarray(full["damping_Nms_rad"]) + dt*np.asarray(full["stiffness_Nm_rad"])
        mass[-len(gain):, -len(gain):] += np.diag(dt*gain)
    elif include_drive:
        mass[joint, joint] += dt*damping

    def add_row(point, axis, finger):
        p = np.asarray(point)
        obj_row = axis @ np.column_stack((np.eye(3), -skew(p-g["object_com"])))
        robot_row = np.zeros(mass.shape[0])
        if finger:
            jac = np.asarray(g["finger_jacobians"][0])
            robot_row = axis @ (jac[:3] - skew(p-g["finger_com"][0]) @ jac[3:])
            obj_row = -obj_row
        robot_rows.append(robot_row)
        object_rows.append(obj_row)

    # Carry the measured slip direction and sharing between the two jaw
    # anchors locally. Traction scales with normal impulse and goes to zero
    # on detachment. Support anchors stick incrementally at their null speeds.
    slip_ratios = []
    for patch in null["friction"]["moving"]:
        impulse = np.asarray(patch["impulse_Ns"])
        norm = np.linalg.norm(impulse)
        if norm > 1e-9:
            add_row(patch["point_m"], impulse/norm, finger=True)
            slip_ratios.append(norm/p0[0])
    moving = slice(n, n+len(slip_ratios))
    support0 = []
    for patch in null["friction"]["support"]:
        for axis in np.eye(3)[:2]:
            add_row(patch["point_m"], axis, finger=False)
            support0.append(float(axis @ patch["impulse_Ns"]))
    support = slice(moving.stop, len(robot_rows))
    jr, jo = np.asarray(robot_rows), np.asarray(object_rows)
    inputs = np.asarray(g["input_columns"])
    robot_contact = np.linalg.solve(mass, jr.T)
    robot_input = np.linalg.solve(mass, inputs)
    w = jr @ robot_contact + jo @ obj @ jo.T
    b = jr @ robot_input
    coupled = w[:, :n].copy()
    coupled[:, 0] += w[:, moving] @ slip_ratios
    ws = w[support, support]
    # A small ridge selects a reproducible load split for redundant anchors.
    ws = ws + np.eye(len(ws))*max(np.diag(ws))*1e-7
    support_normal = np.linalg.solve(ws, -coupled[support])
    support_input = np.linalg.solve(ws, -b[support])
    wn = coupled[:n] + w[:n, support] @ support_normal
    wn += np.eye(n)*max(np.diag(wn))*1e-7
    bn = b[:n] + w[:n, support] @ support_input
    return dict(system=system, dt=dt, p0=p0, wn=wn, bn=bn, support0=np.asarray(support0),
                support_normal=support_normal, support_input=support_input, moving=moving,
                support=support, slip_ratios=np.asarray(slip_ratios), joint=joint, damping=damping,
                robot_contact=robot_contact, robot_input=robot_input, include_drive=include_drive)


def predict(model, inputs):
    s, dt, p0 = model["system"], model["dt"], model["p0"]
    u0 = np.asarray(s["null_velocity_m_s"])
    gap = np.asarray([r["separation_m"] for r in s["witnesses"]])
    bound = np.where(p0 > 1e-10, u0, np.minimum(u0, -gap/dt))
    dose = dt*np.asarray(inputs)
    wn = model["wn"]
    free = u0 - wn@p0 + model["bn"]@dose
    p, slack = solve_unilateral(wn, free-bound)
    delta = p-p0
    ds = model["support_normal"]@delta + model["support_input"]@dose
    contact_delta = np.r_[delta, model["slip_ratios"]*delta[0], ds]
    dq = model["robot_contact"]@contact_delta + model["robot_input"]@dose
    support_impulses = (model["support0"] + ds).reshape(-1, 2)
    support_normal = p[2:].sum()
    required_ratio = (np.linalg.norm(support_impulses, axis=1).sum()/support_normal
                      if support_normal > 1e-10 else None)
    return dict(force_N=(p/dt).tolist(), velocity_m_s=(free+wn@p).tolist(),
                normal_impulse_Ns=p.tolist(), constraint_slack_m_s=slack.tolist(),
                active=(p > 1e-10).tolist(),
                support_required_friction_ratio=required_ratio,
                support_tangent_impulse_Ns=support_impulses.tolist(),
                moving_tangent_magnitudes_Ns=(model["slip_ratios"]*p[0]).tolist(),
                gripper_velocity_delta_rad_s=float(dq[model["joint"]]),
                gripper_drive_delta_Nm=float(-model["damping"]*dq[model["joint"]])
                if model["include_drive"] else None)
