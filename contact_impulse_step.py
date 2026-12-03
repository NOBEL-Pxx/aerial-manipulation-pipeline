"""One-step unilateral contact impulse model, with a supported payload."""

from itertools import combinations

import numpy as np

from contact_local_dynamics import skew


def contact_system(v, finger_witnesses, support_witnesses):
    data = v.robot.data
    mass = data.mass_matrix.torch[0].cpu().numpy().astype(float)
    jac = data.body_com_jacobian_w.torch[0].cpu().numpy().astype(float)
    com = data.body_com_pos_w.torch[0].cpu().numpy()
    obj = v.payload.data.root_com_state_w.torch[0].cpu().numpy()
    obj_mass = float(v.payload.root_view.get_masses().numpy().reshape(-1)[0])
    inertia = v.payload.root_view.get_inertias().numpy().reshape(-1, 3, 3)[0]
    rotation = v.rotation(obj[3:7])
    mobility = np.zeros((6, 6))
    mobility[:3, :3] = np.eye(3) / obj_mass
    mobility[3:, 3:] = np.linalg.inv(rotation @ inertia @ rotation.T)
    robot_rows, payload_rows = [], []
    for body, record in zip((v.MOVING_BODY, v.FIXED_BODY), finger_witnesses, strict=True):
        p, normal = np.asarray(record["point_m"]), np.asarray(record["normal_w"])
        robot_rows.append(normal @ (jac[body, :3] - skew(p-com[body]) @ jac[body, 3:]))
        payload_rows.append(-normal @ np.column_stack((np.eye(3), -skew(p-obj[:3]))))
    for record in support_witnesses:
        p, normal = np.asarray(record["point_m"]), np.asarray(record["normal_w"])
        robot_rows.append(np.zeros(mass.shape[0]))
        payload_rows.append(normal @ np.column_stack((np.eye(3), -skew(p-obj[:3]))))
    j_robot, j_obj = np.asarray(robot_rows), np.asarray(payload_rows)
    axis = v.tool_pose()["rf"][:, 0].copy()
    axis[2] = 0
    axis /= np.linalg.norm(axis)
    root = data.root_com_state_w.torch[0].cpu().numpy()
    inputs = np.column_stack((jac[0, 3:].T @ v.rotation(root[3:7])[:, 0],
                              jac[0, :3].T @ axis))
    w = j_robot @ np.linalg.solve(mass, j_robot.T) + j_obj @ mobility @ j_obj.T
    return dict(mobility=((w+w.T)/2).tolist(),
                velocity_per_wrench_impulse=(j_robot @ np.linalg.solve(mass, inputs)).tolist(),
                witnesses=list(finger_witnesses) + list(support_witnesses),
                generalized=dict(robot_mass=mass.tolist(), object_mobility=mobility.tolist(),
                                 robot_rows=j_robot.tolist(), object_rows=j_obj.tolist(),
                                 input_columns=inputs.tolist(), object_com=obj[:3].tolist(),
                                 finger_com=com[[v.MOVING_BODY, v.FIXED_BODY]].tolist(),
                                 finger_jacobians=jac[[v.MOVING_BODY, v.FIXED_BODY]].tolist()),
                input_order=["roll_Nm", "lateral_N"])


def solve_unilateral(w, q):
    """Solve the small normal LCP by enumerating active contacts."""
    n = len(q)
    for size in range(n + 1):
        for indices in combinations(range(n), size):
            active = np.asarray(indices, dtype=int)
            impulse = np.zeros(n)
            if size:
                impulse[active] = np.linalg.solve(w[np.ix_(active, active)], -q[active])
            slack = q + w @ impulse
            if np.min(impulse) >= -1e-10 and np.min(slack) >= -1e-9:
                return np.maximum(impulse, 0), slack
    raise RuntimeError("No feasible normal-impulse active set")


def predict(system, null_velocity, null_force, dt, inputs):
    """Anchor the one-step bias to an independent zero-input trajectory."""
    w = np.asarray(system["mobility"])
    w += np.eye(len(w)) * np.max(np.diag(w)) * 1e-7
    u0 = np.asarray(null_velocity)
    p0 = np.asarray(null_force) * dt
    gap = np.asarray([r["separation_m"] for r in system["witnesses"]])
    # Bias/restitution at loaded witnesses is inherited from the measured
    # null step. Unloaded witnesses use speculative non-penetration.
    bound = np.where(p0 > 1e-10, u0, np.minimum(u0, -gap/dt))
    free = u0 - w @ p0 + np.asarray(system["velocity_per_wrench_impulse"]) @ (dt*np.asarray(inputs))
    impulse, slack = solve_unilateral(w, free-bound)
    return dict(force_N=(impulse/dt).tolist(), velocity_m_s=(free+w@impulse).tolist(),
                normal_impulse_Ns=impulse.tolist(), constraint_slack_m_s=slack.tolist(),
                active=(impulse > 1e-10).tolist())
