"""Frozen-witness, unilateral contact rollout from measured first-touch state."""

import numpy as np

from contact_impulse_step import solve_unilateral
from grip_compliance import GripCompliance


def rollout(case, steps=30):
    initial = case["initial"]
    system = initial["system"]
    g = system["generalized"]
    dt = case["dt"]
    jr, jo = (np.asarray(g[key], dtype=float) for key in ("robot_rows", "object_rows"))
    mass = np.asarray(g["robot_mass"], dtype=float)
    mo = np.asarray(g["object_mobility"], dtype=float)
    k, d = np.asarray(initial["stiffness"]), np.asarray(initial["damping"])
    count = len(k)
    offset = len(mass)-count
    effective = mass.copy()
    effective[offset:, offset:] += np.diag(dt*d+dt**2*k)
    mr = np.linalg.inv(effective)
    w = jr@mr@jr.T + jo@mo@jo.T
    w += np.eye(len(w))*max(np.diag(w))*1e-7
    v = np.asarray(initial["robot_velocity"], dtype=float)
    vo = np.asarray(initial["object_velocity"], dtype=float)
    q = np.asarray(case["trial"]["touch"]["joint_pos"], dtype=float)
    target = q.copy()
    grip = initial["gripper_index"]
    target[grip] = initial["gripper_pd_target_rad"]
    gap = np.asarray([p["separation_m"] for p in system["witnesses"]], dtype=float)
    axis = np.asarray(initial["load_axis"])
    # Treat the rest of the flight controller as locally balanced about the
    # touch state. At the support, use one resultant tangent along the load.
    to = np.r_[axis, np.zeros(3)]
    wo = float(to@mo@to)
    wn_t = jo@mo@to
    object_mass = 1/mo[0, 0]
    external = np.r_[case["load_N"]*axis + [0., 0., -9.81*object_mass], np.zeros(3)]
    friction = .65  # frozen effective traction coefficient from prior pulse audit
    guard = GripCompliance((-.1, .9), dt=dt, max_deflection=.09)
    guard.enabled = True
    guard.target = target[grip]
    guard.filtered[:] = case["trial"]["touch"]["guard_filtered"]
    force = np.asarray(case["trial"]["touch_force_N"])
    rows = []
    for _ in range(steps):
        target[grip] = guard.update(-.1, q[grip], force)
        p = np.zeros(len(v))
        p[offset:] = dt*(k*(target-q)-d*v[offset:])
        free_v = v + mr@p
        free_o = vo + dt*mo@external
        qn = jr@free_v + jo@free_o + gap/dt
        tangent = 0.
        # Alternating contact solve for the support's 1-D bounded friction.
        for _ in range(8):
            normal, _ = solve_unilateral(w, qn+wn_t*tangent)
            limit = friction*normal[2:].sum()
            tangent = float(np.clip(-(to@free_o+wn_t@normal)/wo, -limit, limit))
        normal, _ = solve_unilateral(w, qn+wn_t*tangent)
        v = free_v + mr@jr.T@normal
        vo = free_o + mo@(jo.T@normal+to*tangent)
        q = q + dt*v[offset:]
        gap = np.maximum(0., gap+dt*(jr@v+jo@vo))
        force = np.array([normal[1], normal[0]])/dt
        rows.append([case["load_N"], force[0], force[1], gap[1],
                     float(axis@vo[:3]), v[offset+grip], target[grip], normal[2:].sum()/dt])
    return np.asarray(rows)
