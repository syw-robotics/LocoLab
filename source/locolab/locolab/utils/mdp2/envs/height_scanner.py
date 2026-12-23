"""Control-rate terrain scans for MDP2 manager environments."""

import newton
import warp as wp

from isaaclab_newton.sensors.ray_caster.newton_raycast_sensor import RayCaster


@wp.kernel(enable_backward=False, module="unique", module_options={"fast_math": True})
def _scan_ground(
    mesh: wp.uint64,
    mask: wp.array(dtype=bool),
    starts: wp.array2d(dtype=wp.vec3),
    directions: wp.array2d(dtype=wp.vec3),
    max_distance: float,
    drift: wp.array(dtype=wp.vec3),
    hits: wp.array2d(dtype=wp.vec3),
    distances: wp.array2d(dtype=float),
    normals: wp.array2d(dtype=wp.vec3),
):
    world, ray = wp.tid()
    if not mask[world]:
        return
    origin, direction = starts[world, ray], directions[world, ray]
    hit = wp.mesh_query_ray(mesh, origin, direction, float(newton.MAXVAL))
    if hit.result and hit.t <= max_distance:
        point = origin + hit.t * direction
        hits[world, ray] = wp.vec3(point[0], point[1], point[2] + drift[world][2])
        distances[world, ray] = hit.t
        # Match Newton's local and world normalizations even for the identity transform.
        normals[world, ray] = wp.normalize(wp.normalize(hit.normal))
    else:
        hits[world, ray] = wp.vec3(wp.inf)
        distances[world, ray] = wp.inf
        normals[world, ray] = wp.vec3(wp.inf)


class ControlStepRayCaster(RayCaster):
    """Advance the clock at physics rate, but query the ground only when read."""

    def _initialize_impl(self):
        super()._initialize_impl()
        self._ground_mesh = None
        # Only a single static, world-space ground mesh can bypass the scene hierarchy.
        model = self.backend.model
        enabled = model.bvh_shape_enabled.numpy()[: model.bvh_shape_count_enabled]
        ground = enabled[model.shape_world.numpy()[enabled] == -1]
        if len(ground) != 1:
            return
        shape = int(ground[0])
        if (
            model.shape_body.numpy()[shape] == -1
            and model.shape_type.numpy()[shape] == newton.GeoType.MESH
            and (model.shape_scale.numpy()[shape] == 1).all()
            and (model.shape_transform.numpy()[shape] == [0, 0, 0, 0, 0, 0, 1]).all()
        ):
            self._ground_mesh = wp.uint64(int(model.shape_source_ptr.numpy()[shape]))

    def _launch_raycast(self):
        if self._ground_mesh is None:
            super()._launch_raycast()
            return
        # Newton masks the writes only. Skip the intersection itself for worlds that did not reset.
        self._update_ray_infos(self._is_outdated)
        wp.launch(
            _scan_ground,
            dim=(self._num_envs, self.num_rays),
            inputs=[
                self._ground_mesh,
                self._is_outdated,
                self._ray_starts_w,
                self._ray_directions_w,
                float(self.cfg.max_distance),
                self.ray_cast_drift.warp,
            ],
            outputs=[self._data._ray_hits_w, self._data._ray_distances, self._data._ray_normals_w],
            device=self._device,
        )

    def update(self, dt, force_recompute=False):
        # MDP2 forces every substep. Newton queries all rays even when no worlds are due.
        super().update(dt, force_recompute=False)
