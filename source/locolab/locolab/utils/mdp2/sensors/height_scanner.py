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

    def set_query_mesh(self, mesh: wp.Mesh):
        """Bind a world-space mesh after sensor initialization and before graph capture."""
        self._query_mesh = mesh
        self._ground_mesh = wp.uint64(mesh.id)
        self._invalidate_buffers()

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

    def _update_buffers_impl(self, env_mask):
        if self._ground_mesh is None:
            super()._update_buffers_impl(env_mask)
        else:
            self._scan_mesh(env_mask)

    def _scan_mesh(self, env_mask):
        # Static ground queries read the sensor pose directly and need no scene BVH refit.
        self._update_ray_infos(env_mask)
        wp.launch(
            _scan_ground,
            dim=(self._num_envs, self.num_rays),
            inputs=[
                self._ground_mesh,
                env_mask,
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


def bind_ground_scanners(scene):
    """Use the shared floor mesh only for terrain height sensors, including the feet."""
    mesh = getattr(scene.terrain, "ground_mesh", None)
    if mesh is None:
        return
    for name, sensor in scene.sensors.items():
        if not isinstance(sensor, RayCaster) or sensor.cfg.mesh_prim_paths != [scene.terrain.cfg.prim_path]:
            continue
        if isinstance(sensor, ControlStepRayCaster):
            sensor.set_query_mesh(mesh)
        elif name == "height_scanner" or name.endswith("_height_scanner"):
            # Plain Newton sensors keep their own update clock and visualization callbacks.
            sensor._ground_mesh = wp.uint64(mesh.id)
            sensor._update_buffers_impl = ControlStepRayCaster._scan_mesh.__get__(sensor)
            sensor._invalidate_buffers()
