"""Bind the shared motion buffers required by tracking rewards and terminations."""

import warp as wp
from isaaclab_experimental import mdp2

from locolab.utils.mdp2.backend import UnsupportedNativeTerm
from locolab.utils.mdp2.registry import _TERM_BINDERS

from ..mdp import rewards, terminations
from . import rewards as warp_rewards
from . import terminations as warp_terminations
from .commands import WarpMotionCommand

_MOTION_TERMS = {
    rewards.motion_global_anchor_position_error_exp: warp_rewards._anchor_pos,
    rewards.motion_global_anchor_orientation_error_exp: warp_rewards._anchor_ori,
    rewards.motion_relative_body_position_error_exp: warp_rewards._body_pos,
    rewards.motion_relative_body_orientation_error_exp: warp_rewards._body_ori,
    rewards.motion_global_body_linear_velocity_error_exp: warp_rewards._body_velocity,
    rewards.motion_global_body_angular_velocity_error_exp: warp_rewards._body_velocity,
    terminations.bad_anchor_pos_z_only: warp_terminations._bad_anchor_height,
    terminations.bad_anchor_ori: warp_terminations._bad_anchor_ori,
    terminations.bad_motion_body_pos_z_only: warp_terminations._bad_body_height,
}


def motion_term(env, cfg, role, path):
    kernel = _MOTION_TERMS[cfg.func]
    command = env.command_manager.get_term(cfg.params["command_name"])
    if type(command) is not WarpMotionCommand:
        if env.native_execution:
            raise UnsupportedNativeTerm(f"{path} ({cfg.func.__name__}): requires WarpMotionCommand.")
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


_TERM_BINDERS.update(dict.fromkeys(_MOTION_TERMS, motion_term))
