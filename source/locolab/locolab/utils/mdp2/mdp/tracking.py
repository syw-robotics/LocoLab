"""Warp MDP2 terms over the tracking command's shared clips and per-world frame cursors."""

from types import FunctionType

import warp as wp
from isaaclab_experimental import mdp2

from isaaclab.utils.warp.math import quat_error_magnitude

from locolab.tasks.manager_based.locomotion.tracking.mdp import rewards, terminations

from .commands.motion import WarpMotionCommand


@wp.func
def _anchor_distance(
    world: int,
    pose: wp.array2d(dtype=wp.transform),
    frames: wp.array(dtype=wp.int64),
    positions: wp.array2d(dtype=wp.vec3),
    origins: wp.array(dtype=wp.vec3),
    anchor: int,
    ref_anchor: int,
):
    return positions[frames[world], ref_anchor] + origins[world] - wp.transform_get_translation(pose[world, anchor])


@wp.func
def _anchor_pos(
    world: int,
    pose: wp.array2d(dtype=wp.transform),
    frames: wp.array(dtype=wp.int64),
    positions: wp.array2d(dtype=wp.vec3),
    origins: wp.array(dtype=wp.vec3),
    anchor: int,
    ref_anchor: int,
    std: float,
):
    d = _anchor_distance(world, pose, frames, positions, origins, anchor, ref_anchor)
    return wp.exp(-wp.dot(d, d) / (std * std))


@wp.func
def _anchor_ori(
    world: int,
    pose: wp.array2d(dtype=wp.transform),
    frames: wp.array(dtype=wp.int64),
    rotations: wp.array2d(dtype=wp.quat),
    anchor: int,
    ref_anchor: int,
    std: float,
):
    angle = quat_error_magnitude(rotations[frames[world], ref_anchor], wp.transform_get_rotation(pose[world, anchor]))
    return wp.exp(-angle * angle / (std * std))


@wp.func
def _body_pos(
    world: int,
    pose: wp.array2d(dtype=wp.transform),
    relative_pos: wp.array2d(dtype=wp.vec3),
    bodies: wp.array(dtype=wp.int64),
    selected: wp.array(dtype=int),
    std: float,
):
    total = float(0)
    for k in range(selected.shape[0]):
        j = selected[k]
        d = relative_pos[world, j] - wp.transform_get_translation(pose[world, bodies[j]])
        total += wp.dot(d, d)
    return wp.exp(-total / (float(selected.shape[0]) * std * std))


@wp.func
def _body_ori(
    world: int,
    pose: wp.array2d(dtype=wp.transform),
    relative_ori: wp.array2d(dtype=wp.quat),
    bodies: wp.array(dtype=wp.int64),
    selected: wp.array(dtype=int),
    std: float,
):
    total = float(0)
    for k in range(selected.shape[0]):
        j = selected[k]
        angle = quat_error_magnitude(relative_ori[world, j], wp.transform_get_rotation(pose[world, bodies[j]]))
        total += angle * angle
    return wp.exp(-total / (float(selected.shape[0]) * std * std))


@wp.func
def _body_velocity(
    world: int,
    pose: wp.array2d(dtype=wp.transform),
    velocity: wp.array2d(dtype=wp.spatial_vector),
    com_offset: wp.array2d(dtype=wp.vec3),
    reference: wp.array2d(dtype=wp.vec3),
    frames: wp.array(dtype=wp.int64),
    bodies: wp.array(dtype=wp.int64),
    selected: wp.array(dtype=int),
    angular: bool,
    std: float,
):
    total = float(0)
    for k in range(selected.shape[0]):
        j = selected[k]
        b = bodies[j]
        vel = velocity[world, b]
        v = wp.spatial_bottom(vel)
        if not angular:
            offset = wp.quat_rotate(wp.transform_get_rotation(pose[world, b]), com_offset[world, b])
            v = wp.spatial_top(vel) - wp.cross(v, offset)
        d = reference[frames[world], j] - v
        total += wp.dot(d, d)
    return wp.exp(-total / (float(selected.shape[0]) * std * std))


@wp.func
def _bad_anchor_height(
    world: int,
    pose: wp.array2d(dtype=wp.transform),
    frames: wp.array(dtype=wp.int64),
    positions: wp.array2d(dtype=wp.vec3),
    origins: wp.array(dtype=wp.vec3),
    anchor: int,
    ref_anchor: int,
    threshold: float,
):
    return wp.abs(_anchor_distance(world, pose, frames, positions, origins, anchor, ref_anchor)[2]) > threshold


@wp.func
def _bad_anchor_ori(
    world: int,
    pose: wp.array2d(dtype=wp.transform),
    frames: wp.array(dtype=wp.int64),
    rotations: wp.array2d(dtype=wp.quat),
    anchor: int,
    ref_anchor: int,
    threshold: float,
):
    a = rotations[frames[world], ref_anchor]
    b = wp.transform_get_rotation(pose[world, anchor])
    return wp.abs(2.0 * ((a[0] * a[0] + a[1] * a[1]) - (b[0] * b[0] + b[1] * b[1]))) > threshold


@wp.func
def _bad_body_height(
    world: int,
    pose: wp.array2d(dtype=wp.transform),
    relative_pos: wp.array2d(dtype=wp.vec3),
    bodies: wp.array(dtype=wp.int64),
    selected: wp.array(dtype=int),
    threshold: float,
):
    for k in range(selected.shape[0]):
        j = selected[k]
        if wp.abs(relative_pos[world, j][2] - wp.transform_get_translation(pose[world, bodies[j]])[2]) > threshold:
            return True
    return False


_MOTION_TERMS = {
    rewards.motion_global_anchor_position_error_exp: _anchor_pos,
    rewards.motion_global_anchor_orientation_error_exp: _anchor_ori,
    rewards.motion_relative_body_position_error_exp: _body_pos,
    rewards.motion_relative_body_orientation_error_exp: _body_ori,
    rewards.motion_global_body_linear_velocity_error_exp: _body_velocity,
    rewards.motion_global_body_angular_velocity_error_exp: _body_velocity,
    terminations.bad_anchor_pos_z_only: _bad_anchor_height,
    terminations.bad_anchor_ori: _bad_anchor_ori,
    terminations.bad_motion_body_pos_z_only: _bad_body_height,
}


def motion_term(env, cfg, role):
    kernel = _MOTION_TERMS.get(cfg.func) if isinstance(cfg.func, FunctionType) else None
    if kernel is None:
        return None
    command = env.command_manager.get_term(cfg.params["command_name"])
    if type(command) is not WarpMotionCommand:
        return None
    robot = mdp2.Entity(command.cfg.asset_name)
    args = kernel.input_types
    inputs = {"pose": robot.body_link_pose_w}
    params = {k: v for k, v in cfg.params.items() if k in args}
    if "anchor" in args:
        params.update(anchor=command.robot_anchor_body_index, ref_anchor=command.motion_anchor_body_index)
    if "origins" in args:
        inputs["origins"] = mdp2.Entity("scene").env_origins
    if "frames" in args:
        params["frames"] = wp.from_torch(command.time_steps)
    if "selected" in args:
        names = cfg.params.get("body_names")
        indices = range(command.num_bodies) if names is None else [command.cfg.body_names.index(n) for n in names]
        params["selected"] = wp.array(list(indices), dtype=int, device=env.device)
        params["bodies"] = wp.from_torch(command.body_ids)
    for name, tensor, dtype in (
        ("positions", command.motion.body_pos_w, wp.vec3),
        ("rotations", command.motion.body_quat_w, wp.quat),
        ("relative_pos", command.body_pos_relative_w, wp.vec3),
        ("relative_ori", command.body_quat_relative_w, wp.quat),
    ):
        if name in args:
            params[name] = wp.from_torch(tensor, dtype=dtype)
    if "velocity" in args:
        angular = cfg.func is rewards.motion_global_body_angular_velocity_error_exp
        reference = command.motion.body_ang_vel_w if angular else command.motion.body_lin_vel_w
        inputs["velocity"] = robot.body_com_vel_w
        params.update(
            angular=angular,
            reference=wp.from_torch(reference, dtype=wp.vec3),
            com_offset=command.robot.data.body_com_pos_b.warp,
        )
    return role(mdp2.Term(warp=kernel), inputs=inputs, params=params)
