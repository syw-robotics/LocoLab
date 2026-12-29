"""Tracking terminations for anchor and body errors."""

import warp as wp

from .rewards import _anchor_distance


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
