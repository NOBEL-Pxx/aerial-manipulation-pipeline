"""Carry and seat the payload on the destination support before opening."""

import numpy as np


def place(v, requested, sample, display):
    from isaaclab_physx.physics import PhysxManager

    support = PhysxManager.get_physics_sim_view().create_rigid_contact_view(
        "/World/envs/env_0/Payload", filter_patterns=["/World/Post2"], max_contact_data_count=64)
    target_xy = np.array([.6, 2.])
    rows = []

    def tick(phase, opening=None):
        if opening is None:
            grip = float(v.read_state()[-1][5])
            target = v.guard.update(requested, grip, v.contact_forces())
            v.sink.command_angle(v.Q_PRE[:5], target)
        else:
            v.sink.command(v.Q_PRE[:5], opening)
        v.apply_physics()
        row = sample()
        row["phase"] = phase
        row["support_N"] = float(np.linalg.norm(support.get_contact_force_matrix(dt=v.DT).numpy()))
        row["xy_error_mm"] = float(1000*np.linalg.norm(np.asarray(row["obj"][:2])-target_xy))
        rows.append(row)
        if len(rows) % 8 == 0:
            display(f"{phase} | Alignment {row['xy_error_mm']:.1f} mm | Support {row['support_N']:.2f} N")
        return row

    def align(max_step):
        error = target_xy-v.payload_pos()[:2]
        velocity = v.payload.data.root_lin_vel_w.torch[0, :2].numpy()
        v.flight.ref[:2] += np.clip(.035*error-.012*velocity, -max_step, max_step)

    def fail(reason):
        v.flight.ref[:] = v.read_state()[0]
        return dict(placement_passed=False, placement_reason=reason), rows

    steady = 0
    for _ in range(1500):
        align(.0015)
        row = tick("Transport / align")
        speed = float(np.linalg.norm(v.payload.data.root_lin_vel_w.torch[0, :2].numpy()))
        steady = steady+1 if row["xy_error_mm"] <= 3 and speed < .008 else 0
        if min(row["force_N"]) <= .01:
            return fail("Bilateral grip lost during transport")
        if steady >= 20:
            break
    else:
        return fail("Transport alignment timeout")

    steady = 0
    for _ in range(1150):
        align(.00025)
        if v.payload_pos()[2] > 1.0145 and rows[-1]["support_N"] < .12:
            v.flight.ref[2] -= .00022
        row = tick("Seat on support")
        speed = float(np.linalg.norm(v.payload.data.root_lin_vel_w.torch[0].numpy()))
        seated = (row["xy_error_mm"] <= 3 and abs(row["obj"][2]-1.015) <= .003
                  and speed < .008 and row["support_N"] >= .12)
        steady = steady+1 if seated else 0
        if steady >= 20:
            break
        if row["obj"][2] < 1.010:
            return fail("Object descended below destination support")
    else:
        return fail("Support not confirmed; release inhibited")

    seated_force = row["support_N"]
    for frame in range(90):
        row = tick("Release", min(1., (frame+1)/60))
        if row["obj"][2] < 1.010:
            return fail("Object fell during release")
    for _ in range(90):
        v.flight.ref[2] += .0008
        tick("Retract", 1.)
    verified = [tick("Verify placement", 1.) for _ in range(120)]
    passed = all(r["xy_error_mm"] <= 5 and abs(r["obj"][2]-1.015) <= .003
                 and r["support_N"] >= .12 and max(r["force_N"]) <= .01 for r in verified)
    return dict(placement_passed=passed, seated_force_N=seated_force,
                placement_xy_peak_mm=max(r["xy_error_mm"] for r in verified),
                placement_z_peak_mm=max(1000*abs(r["obj"][2]-1.015) for r in verified),
                placement_verify_s=120*v.DT), rows
