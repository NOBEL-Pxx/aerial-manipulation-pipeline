"""Read the filtered PhysX contact manifold and matched rigid-body state."""

import numpy as np


def state(scene):
    robot, payload = scene.robot.data, scene.payload.data
    return dict(
        root=robot.root_link_state_w.torch[0].tolist(),
        payload=payload.root_link_state_w.torch[0].tolist(),
        joint_pos=robot.joint_pos.torch[0].tolist(),
        joint_vel=robot.joint_vel.torch[0].tolist(),
        joint_target=scene.sink.last.tolist(),
        ref=scene.flight.ref.tolist(),
        ref_velocity=scene.flight.ref_velocity.tolist(),
        integrators=[scene.flight.zi, scene.flight.xi_x, scene.flight.xi_y],
        filtered_rate=(None if scene.flight.filtered_rate is None else
                       scene.flight.filtered_rate.tolist()),
        guard_target=scene.guard.target,
        guard_filtered=scene.guard.filtered.tolist(),
        guard_opening=scene.guard.opening,
    )


def contact_views(scene):
    from isaaclab_physx.physics import PhysxManager

    view = PhysxManager.get_physics_sim_view()
    base = "/World/envs/env_0/Follower/base_link/MountedArm/SO101"
    return {
        label: view.create_rigid_contact_view(
            f"{base}/{name}", filter_patterns=["/World/envs/env_0/Payload"],
            max_contact_data_count=64,
        )
        for label, name in (("fixed", "gripper"), ("moving", "moving_jaw_so101_v1"))
    }


def manifold(view, dt, finger_state, object_state):
    read = getattr(view, "get_normal_contact_data", None) or view.get_contact_data
    force, points, normals, distance, counts, starts = [x.numpy() for x in read(dt=dt)]
    force, distance = force.reshape(-1), distance.reshape(-1)
    points, normals = points.reshape(-1, 3), normals.reshape(-1, 3)
    result = []
    for count, start in zip(counts.flat, starts.flat, strict=True):
        for index in range(int(start), int(start + count)):
            if index >= len(force):
                raise RuntimeError("PhysX contact buffer overflow")
            point, normal = points[index], normals[index]
            finger_velocity = finger_state[7:10] + np.cross(
                finger_state[10:13], point - finger_state[:3])
            object_velocity = object_state[7:10] + np.cross(
                object_state[10:13], point - object_state[:3])
            result.append(dict(
                point_m=point.tolist(), normal_w=normal.tolist(),
                normal_force_N=float(force[index]), separation_m=float(distance[index]),
                finger_velocity_m_s=finger_velocity.tolist(),
                object_velocity_m_s=object_velocity.tolist(),
                relative_normal_velocity_m_s=float((finger_velocity - object_velocity) @ normal),
            ))
    return result


def contacts(scene, views):
    robot, payload = scene.robot.data, scene.payload.data
    obj = payload.root_com_state_w.torch[0].cpu().numpy()
    return {
        label: manifold(views[label], scene.DT,
                        robot.body_com_state_w.torch[0, body].cpu().numpy(), obj)
        for label, body in (("fixed", scene.FIXED_BODY), ("moving", scene.MOVING_BODY))
    }
