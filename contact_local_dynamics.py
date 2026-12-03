"""Instantaneous normal-contact dynamics at the measured PhysX witness points."""

import numpy as np


def skew(vector):
    x, y, z = vector
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def snapshot_model(v, manifold):
    """Compute free-payload mobility, excluding the supporting post and friction."""
    if not all(manifold.values()):
        return {"available": False, "reason": "one finger has no collision witness"}
    first = max(manifold["moving"], key=lambda row: row["normal_force_N"])
    second = min(manifold["fixed"], key=lambda row: row["separation_m"])
    witnesses = (first, second)
    data = v.robot.data
    mass = data.mass_matrix.torch[0].cpu().numpy().astype(float)
    jacobian = data.body_com_jacobian_w.torch[0].cpu().numpy()
    root_com = data.root_com_state_w.torch[0].cpu().numpy()
    obj = v.payload.data.root_com_state_w.torch[0].cpu().numpy()
    robot_vel = np.r_[root_com[7:], data.joint_vel.torch[0].cpu().numpy()]
    object_mass = float(v.payload.root_view.get_masses().numpy().reshape(-1)[0])
    inertia_local = v.payload.root_view.get_inertias().numpy().reshape(-1, 3, 3)[0]
    obj_rotation = v.rotation(obj[3:7])
    inertia = obj_rotation @ inertia_local @ obj_rotation.T
    object_mobility = np.zeros((6, 6))
    object_mobility[:3, :3] = np.eye(3)/object_mass
    object_mobility[3:, 3:] = np.linalg.inv(inertia)
    robot_rows, object_rows, consistency = [], [], []
    for body, record in zip((v.MOVING_BODY, v.FIXED_BODY), witnesses, strict=True):
        p = np.asarray(record["point_m"])
        normal = np.asarray(record["normal_w"])
        com = data.body_com_pos_w.torch[0, body].cpu().numpy()
        j = jacobian[body]
        finger_point_j = j[:3] - skew(p-com) @ j[3:]
        object_point_j = np.column_stack((np.eye(3), -skew(p-obj[:3])))
        robot_rows.append(normal @ finger_point_j)
        object_rows.append(-normal @ object_point_j)
        consistency.append(float(np.linalg.norm(
            finger_point_j @ robot_vel - record["finger_velocity_m_s"])))
    robot_j, object_j = np.asarray(robot_rows), np.asarray(object_rows)
    # Generalized force at the base-link COM. These are incremental channels;
    # absolute accelerations additionally require gravity, bias and contact terms.
    r = v.rotation(root_com[3:7])
    base_j = jacobian[0]
    axis = v.tool_pose()["rf"][:, 0].copy()
    axis[2] = 0.
    axis /= np.linalg.norm(axis)
    inputs = np.column_stack((
        base_j[:3].T @ r[:, 2],
        base_j[3:].T @ r,
        base_j[:3].T @ axis,
    ))
    result = {}
    for label, offset in (("floating", 0), ("locked", 6)):
        j = robot_j[:, offset:]
        combined = np.column_stack((j.T, inputs[offset:]))
        response = j @ np.linalg.solve(mass[offset:, offset:], combined)
        w = response[:, :2] + object_j @ object_mobility @ object_j.T
        raw = response[:, 2:]
        ratio = w[1, 0] / w[0, 0]
        result[label] = dict(mobility=w.tolist(), free_gap_accel_per_input=raw.tolist(),
                             first_force_per_input=(-raw[0]/w[0, 0]).tolist(),
                             second_gap_accel_per_input=(raw[1] - ratio*raw[0]).tolist())
    return dict(available=max(consistency) <= .0001,
                model="normal-only, free payload, fixed contact witnesses",
                input_order=["collective_N", "roll_Nm", "pitch_Nm", "yaw_Nm", "direct_axis_N"],
                contact_order=["moving", "fixed"], witnesses=witnesses,
                jacobian_velocity_error_m_s=consistency, regimes=result)
