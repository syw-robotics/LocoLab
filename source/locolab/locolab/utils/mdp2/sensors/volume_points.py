"""Control-rate penetration rewards for headless Newton environments."""

import torch
import warp as wp

from locolab.assets.sensors.volume_points import VolumePoints
from locolab.utils.warp.cylinder import CylinderSpatialGrid
from locolab.utils.warp.kernels import cylinder_penetration_offset, quat_apply_xyzw


@wp.kernel(enable_backward=False, module="unique")
def _cylinder_cost(
    env_ids: wp.array(dtype=int),
    bodies: wp.array(dtype=wp.int64),
    poses: wp.array2d(dtype=wp.transform),
    velocities: wp.array2d(dtype=wp.spatial_vector),
    pattern: wp.array(dtype=wp.vec3),
    min_speed: float,
    starts: wp.array(dtype=wp.vec3),
    ends: wp.array(dtype=wp.vec3),
    radii: wp.array(dtype=float),
    offsets: wp.array(dtype=int),
    indices: wp.array(dtype=int),
    resolution: wp.vec3i,
    lower: wp.vec3,
    cell_size: wp.vec3,
    cost: wp.array(dtype=float),
):
    # A block owns one enabled world. Lanes stride over flattened [body, point]
    # indices, so even a pattern larger than the block needs no intermediate tensor.
    row, lane = wp.tid()
    world = env_ids[row]
    count = pattern.shape[0]
    total = float(0)
    for k in range(lane, bodies.shape[0] * count, wp.block_dim()):
        body = bodies[k // count]
        pose = poses[world, body]
        origin = wp.transform_get_translation(pose)
        q = wp.transform_get_rotation(pose)
        point = origin + quat_apply_xyzw(q[3], q[0], q[1], q[2], pattern[k % count])
        # Query the sample's cell, even if the link origin is in a different one.
        hit = cylinder_penetration_offset(point, starts, ends, radii, offsets, indices, resolution, lower, cell_size)
        depth = wp.length(hit)
        # Misses contribute zero without a velocity load.
        if depth > 0.0:
            v = velocities[world, body]
            speed = wp.length(wp.spatial_top(v) + wp.cross(wp.spatial_bottom(v), point - origin))
            total += (wp.max(speed, min_speed) + 1.0e-6) * depth
    # Lanes without a hit must also participate in the block reduction.
    result = wp.tile_sum(wp.tile(total))[0]
    if lane == 0:
        cost[world] = result


class ControlStepVolumePoints(VolumePoints):
    """Compute a scalar cost after physics without materializing point buffers for every step."""

    def _initialize_impl(self):
        super()._initialize_impl()
        self.penetration_cost = torch.zeros(self._num_envs, device=self.device)

    def update(self, dt, force_recompute=False):
        # Physics advances the clock at each substep. Only the final pose is scored.
        super().update(dt, force_recompute=False)

    def set_enabled_env_mask(self, enabled_env_mask):
        super().set_enabled_env_mask(enabled_env_mask)
        self.penetration_cost.zero_()

    def _clear_penetration(self, env_ids_i32):
        # The control step always refreshes the full active set, including during graph capture.
        self._data.penetration_offset.zero_()

    def _update_buffers_impl(self, env_mask):
        ids = self._active_env_ids(slice(None))
        self._refresh_volume_points(ids)
        self._refresh_penetration_offset(ids)

    def update_penetration_cost(self, min_speed: float):
        """Sum speed-weighted penetration over all points once per control step."""
        ids = self._enabled_env_ids_i32
        if ids is None:
            ids = self._all_env_ids_i32
        if not ids.numel():
            return

        grid = None
        if len(self._virtual_obstacles) == 1:
            (obstacle,) = self._virtual_obstacles.values()
            grid = getattr(obstacle, "cylinders", None)
        if self._articulation is None or not isinstance(grid, CylinderSpatialGrid):
            self._compute_pointwise_cost(min_speed)
            return

        # One warp handles small foot patterns. Dense whole-body patterns benefit from more lanes.
        num_points = self.num_bodies * self._volume_points_pattern.shape[0]
        if num_points <= 128:
            block_dim = 32
        elif num_points <= 2048:
            block_dim = 128
        else:
            block_dim = 256

        data = self._articulation.data
        wp.launch_tiled(
            _cylinder_cost,
            dim=ids.numel(),
            block_dim=block_dim,
            inputs=[
                wp.from_torch(ids),
                wp.from_torch(self._body_ids),
                data.body_link_pose_w.warp,
                data.body_com_vel_w.warp,
                wp.from_torch(self._volume_points_pattern, dtype=wp.vec3),
                min_speed,
                *grid.kernel_args(),
                wp.from_torch(self.penetration_cost),
            ],
            device=self.device,
        )

    def _compute_pointwise_cost(self, min_speed: float):
        # Mixed obstacles must merge their deepest hits per point before summation.
        self._update_buffers_impl(None)
        depth = torch.linalg.vector_norm(self._data.penetration_offset, dim=-1)
        speed = torch.linalg.vector_norm(self._data.points_vel_w, dim=-1).clamp_min_(min_speed)
        self.penetration_cost.copy_(((speed + 1.0e-6) * depth).sum((1, 2)))
