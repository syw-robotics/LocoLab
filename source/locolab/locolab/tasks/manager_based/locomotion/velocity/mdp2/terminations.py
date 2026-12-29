"""Warp terminations for velocity tasks."""

import warp as wp
from isaaclab_experimental.mdp2 import mdp as native

from locolab.utils.mdp2.registry import _TERMS, warp_for

from ..mdp import terminations
from .rewards import _contact

_TERMS[terminations.bad_orientation] = native.bad_orientation
_TERMS[terminations.root_height_below_minimum] = native.root_height_below_minimum


@warp_for(terminations.illegal_contact)
@wp.func
def illegal_contact(
    world: int, net_forces_w_history: wp.array3d(dtype=wp.vec3), sensor_ids: wp.array(dtype=int), threshold: float
):
    for k in range(sensor_ids.shape[0]):  # noqa: SIM110 - Warp kernels require an explicit loop.
        if _contact(world, net_forces_w_history, sensor_ids[k], threshold):
            return True
    return False


def _terrain_limits(env, cfg):
    distance = cfg.params.get("out_of_bounds_distance", 4.0)
    return {"x_limit": cfg.func._half_width + distance, "y_limit": cfg.func._half_height + distance}


@warp_for(terminations.terrain_out_of_bounds, bind_cfg=_terrain_limits)
@wp.func
def terrain_out_of_bounds(world: int, root_link_pose_w: wp.array(dtype=wp.transform), x_limit: float, y_limit: float):
    pos = wp.transform_get_translation(root_link_pose_w[world])
    return wp.abs(pos[0]) > x_limit or wp.abs(pos[1]) > y_limit
