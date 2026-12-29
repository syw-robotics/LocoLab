"""Warp implementations for Isaac Lab rewards that require additional scene inputs."""

import warp as wp

from isaaclab.envs import mdp

from ..registry import warp_for

# Manager rewards with equivalent Isaac Lab MDP2 implementations.
NATIVE_REWARDS = (
    "action_rate_l2",
    "is_alive",
    "is_terminated",
    "joint_vel_l2",
    "joint_acc_l2",
    "joint_torques_l2",
    "joint_deviation_l1",
    "joint_pos_limits",
    "flat_orientation_l2",
    "lin_vel_z_l2",
    "ang_vel_xy_l2",
    "base_height_l2",
    "track_lin_vel_xy_exp",
    "track_ang_vel_z_exp",
    "track_lin_vel_xy_yaw_frame_exp",
    "track_ang_vel_z_world_exp",
)


@warp_for(mdp.applied_torque_limits)
@wp.func
def applied_torque_limits(
    world: int,
    applied_effort: wp.array2d(dtype=float),
    computed_effort: wp.array2d(dtype=float),
    joint_ids: wp.array(dtype=int),
):
    total = float(0)
    for k in range(joint_ids.shape[0]):
        j = joint_ids[k]
        total += wp.abs(applied_effort[world, j] - computed_effort[world, j])
    return total


def scanned_height_params(env, cfg):
    rays = env.scene[cfg.params["sensor_cfg"].name].data.ray_hits_w.warp
    indices = getattr(cfg.func, "_ray_indices", None)
    return {
        "rays": rays,
        "indices": (
            wp.array(range(rays.shape[1]), dtype=int, device=env.device)
            if indices is None
            else wp.from_torch(indices.int())
        ),
    }


@wp.func
def scanned_height(
    world: int,
    root_link_pose_w: wp.array(dtype=wp.transform),
    rays: wp.array2d(dtype=wp.vec3),
    indices: wp.array(dtype=int),
    target_height: float,
):
    total = float(0)
    for k in range(indices.shape[0]):
        total += wp.clamp(rays[world, indices[k]][2], -10.0, 10.0)
    error = wp.transform_get_translation(root_link_pose_w[world])[2] - (target_height + total / float(indices.shape[0]))
    return error * error
