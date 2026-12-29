"""Tracking rewards for reference motion and self-collision."""

import warp as wp
from isaaclab_experimental import mdp2

from isaaclab.utils.warp.math import quat_error_magnitude

from locolab.utils.mdp2.registry import _TERM_BINDERS

from ..mdp import rewards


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


@wp.kernel
def _filter_contacts(history: wp.array4d(dtype=wp.vec3), threshold: float, hits: wp.array2d(dtype=int)):
    world, h, body, other = wp.tid()
    if wp.length(history[world, h, body, other]) > threshold:
        wp.atomic_max(hits, world, h, 1)


@wp.kernel
def _count_contacts(hits: wp.array2d(dtype=int), out: wp.array(dtype=float)):
    world = wp.tid()
    for h in range(hits.shape[1]):
        out[world] += float(hits[world, h])


def self_collision_cost(env, cfg, make, _path):
    sensors = [env.scene[name] for name in cfg.params["sensor_names"]]
    histories = [s.data.normal_force_matrix_w_history for s in sensors]
    buffers = [(h.warp, wp.zeros(h.shape[:2], dtype=int, device=env.device)) for h in histories if h is not None]
    threshold = cfg.params.get("force_threshold", 10.0)

    def compute(out):
        out.zero_()
        for history, hits in buffers:
            hits.zero_()
            wp.launch(_filter_contacts, history.shape, [history, threshold, hits], device=env.device)
            wp.launch(_count_contacts, env.num_envs, [hits, out], device=env.device)

    return make(mdp2.Term(warp=compute))


_TERM_BINDERS[rewards.self_collision_cost] = self_collision_cost
