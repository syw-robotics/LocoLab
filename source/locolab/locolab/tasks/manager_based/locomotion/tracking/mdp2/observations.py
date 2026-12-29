"""Observe reference and robot body poses relative to the tracking anchor."""

import warp as wp
from isaaclab_experimental import mdp2

from locolab.utils.mdp2.mdp.observations import _BINDERS, _vector

from ..mdp import observations
from .commands import WarpMotionCommand


@wp.func
def _relative(
    world: int,
    col: int,
    pose: wp.array2d(dtype=wp.transform),
    frames: wp.array(dtype=wp.int64),
    positions: wp.array2d(dtype=wp.vec3),
    rotations: wp.array2d(dtype=wp.quat),
    origins: wp.array(dtype=wp.vec3),
    bodies: wp.array(dtype=wp.int64),
    anchor: int,
    ref_anchor: int,
    reference: bool,
    orientation: bool,
):
    base = pose[world, anchor]
    f = frames[world]
    if orientation:
        q = wp.quat_identity()
        if reference:
            q = rotations[f, ref_anchor]
        else:
            q = wp.transform_get_rotation(pose[world, bodies[col // 6]])
        mat = wp.quat_to_matrix(wp.quat_inverse(wp.transform_get_rotation(base)) * q)
        return mat[(col % 6) // 2, col % 2]
    p = wp.vec3()
    if reference:
        p = positions[f, ref_anchor] + origins[world]
    else:
        p = wp.transform_get_translation(pose[world, bodies[col // 3]])
    return wp.quat_rotate_inv(wp.transform_get_rotation(base), p - wp.transform_get_translation(base))[col % 3]


def _bind_motion(env, cfg, _shape):
    cmd = env.command_manager.get_term(cfg.params["command_name"])
    if not isinstance(cmd, WarpMotionCommand):
        return None
    reference = cfg.func in (observations.motion_anchor_pos_b, observations.motion_anchor_ori_b)
    orientation = cfg.func in (observations.motion_anchor_ori_b, observations.robot_body_ori_b)
    width = (6 if orientation else 3) * (1 if reference else cmd.num_bodies)
    return _vector(
        _relative,
        width,
        inputs={"pose": mdp2.Entity(cmd.cfg.asset_name).body_link_pose_w, "origins": mdp2.Entity("scene").env_origins},
        frames=cmd._frames_wp,
        positions=wp.from_torch(cmd.motion.body_pos_w, dtype=wp.vec3),
        rotations=wp.from_torch(cmd.motion.body_quat_w, dtype=wp.quat),
        bodies=wp.from_torch(cmd.body_ids),
        anchor=cmd.robot_anchor_body_index,
        ref_anchor=cmd.motion_anchor_body_index,
        reference=reference,
        orientation=orientation,
    )


_BINDERS.update(
    {
        observations.motion_anchor_pos_b: _bind_motion,
        observations.motion_anchor_ori_b: _bind_motion,
        observations.robot_body_pos_b: _bind_motion,
        observations.robot_body_ori_b: _bind_motion,
    }
)
