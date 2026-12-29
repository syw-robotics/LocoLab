"""Newton mesh queries for large batches of primitive colliders on rough terrain."""

import math

import numpy as np
import warp as wp
from newton import GeoType


@wp.kernel(enable_backward=False, module="unique")
def _group_triangles(types: wp.array[int], pairs: wp.array[wp.vec3i], count: wp.array[int], blocks: int):
    """Group foot and wheel tests to reduce warp divergence in Newton's GJK kernel."""
    block, lane = wp.tid()
    width = wp.block_dim()
    # Leave the partial block untouched. Every lane must participate in the scan.
    for tile in range(block, wp.min(count[0], pairs.shape[0]) // width, blocks):
        start = tile * width
        pair = wp.vec3i(pairs[start + lane])
        kind = types[pair[1]]
        foot = kind == GeoType.SPHERE or kind == GeoType.CYLINDER
        # The scan synchronizes all reads before feet scatter left and other shapes right.
        feet_before = wp.untile(wp.tile_scan_exclusive(wp.tile(int(foot))))
        offset = feet_before if foot else width - 1 - (lane - feet_before)
        pairs[start + offset] = pair


@wp.struct
class _TerrainGrid:
    origin: wp.vec2i
    heights: wp.array2d[wp.vec2]
    offsets: wp.array[int]
    faces: wp.array[int]


@wp.func
def _cell(p: wp.vec3, grid: _TerrainGrid) -> wp.vec2i:
    return wp.vec2i(
        wp.clamp(int(wp.floor(4.0 * p[0])) - grid.origin[0], 0, grid.heights.shape[0] - 1),
        wp.clamp(int(wp.floor(4.0 * p[1])) - grid.origin[1], 0, grid.heights.shape[1] - 1),
    )


@wp.kernel(enable_backward=False, module="unique")
def _index_terrain(mesh_id: wp.uint64, grid: _TerrainGrid):
    """Count, then store the triangles overlapping each 25 cm square of static terrain."""
    i, j = wp.tid()
    x, y = 0.25 * float(grid.origin[0] + i), 0.25 * float(grid.origin[1] + j)
    query = wp.mesh_query_aabb(mesh_id, wp.vec3(x, y, -wp.inf), wp.vec3(x + 0.25, y + 0.25, wp.inf))
    mesh = wp.mesh_get(mesh_id)
    tile = i * grid.heights.shape[1] + j
    zmin, zmax = float(wp.inf), float(-wp.inf)
    count, face = int(0), int(0)
    while wp.mesh_query_aabb_next(query, face):
        if grid.faces:
            grid.faces[grid.offsets[tile] + count] = face
        else:
            for k in range(wp.static(3)):
                z = mesh.points[mesh.indices[3 * face + k]][2]
                zmin, zmax = wp.min(zmin, z), wp.max(zmax, z)
        count += 1
    if not grid.faces:
        grid.heights[i, j] = wp.vec2(zmin, zmax)
        grid.offsets[tile] = count


def _terrain_grid(model, mesh):
    if model.shape_count < 4096 or not np.all(model.shape_scale.numpy()[mesh] == 1.0):
        return None
    mesh_id = model.shape_source_ptr.numpy()[mesh]
    lower = np.floor(4 * model.shape_collision_aabb_lower.numpy()[mesh, :2]).astype(int)
    upper = np.floor(4 * model.shape_collision_aabb_upper.numpy()[mesh, :2]).astype(int)
    shape = tuple(map(int, upper - lower + 1))
    # Keep BVH traversal for very large maps and placeholder meshes.
    if not mesh_id or math.prod(shape) > 1024**2:
        return None
    device = model.device
    grid = _TerrainGrid()
    grid.origin = wp.vec2i(*lower)
    grid.heights = wp.empty(shape, dtype=wp.vec2, device=device)
    grid.offsets = wp.zeros(math.prod(shape) + 1, dtype=int, device=device)
    inputs = [wp.uint64(mesh_id), grid]
    wp.launch(_index_terrain, dim=shape, inputs=inputs, device=device, record_tape=False)
    wp.utils.array_scan(grid.offsets, grid.offsets, inclusive=False)
    grid.faces = wp.empty(int(grid.offsets.numpy()[-1]), dtype=int, device=device)
    wp.launch(_index_terrain, dim=shape, inputs=inputs, device=device, record_tape=False)
    return grid


def install_mesh_queries(backend):
    """Specialize only this scene's many-pair launch, before MDP2 captures its first step."""
    pipeline = backend.collision_pipeline
    if pipeline is None or not backend.device.is_cuda:
        return
    narrow = pipeline.narrow_phase
    kernel = getattr(narrow, "_midphase_narrow_kernel", None)
    if kernel is None or narrow.has_heightfields or getattr(backend.model, "_has_variant_rows", False):
        return

    # Newton launches 8 single-warp blocks for each 256-thread block in the small-batch path.
    # Keep its original kernel for other layouts, custom pipelines and unsupported Newton builds.
    try:
        from newton._src.geometry.collision_core import (
            _compute_mesh_vs_convex_query_aabb,
            _mesh_triangle_is_front_facing_local,
            get_triangle_shape_from_mesh,
        )
        from newton._src.geometry.contact_reduction_global import BETA_THRESHOLD
        from newton._src.geometry.narrow_phase import (
            _MIDPHASE_NARROW_TILE_SIZE,
            _create_find_mesh_triangle_overlaps_kernel,
        )
        from newton._src.geometry.support_function import closest_point_on_triangle
        from newton._src.utils.heightfield import HeightfieldData
    except ImportError:
        return
    if _MIDPHASE_NARROW_TILE_SIZE != 32 or kernel is not _create_find_mesh_triangle_overlaps_kernel(8):
        return
    kinds = backend.model.shape_type.numpy()
    meshes = np.flatnonzero(kinds == GeoType.MESH)
    if len(meshes) != 1 or backend.model.shape_body.numpy()[meshes[0]] != -1:
        return
    if not np.isin(kinds, [GeoType.MESH, GeoType.SPHERE, GeoType.BOX, GeoType.CAPSULE, GeoType.CYLINDER]).all():
        return
    prune_triangles = narrow.reduce_contacts and bool(
        np.isin(kinds, [GeoType.SPHERE, GeoType.CAPSULE, GeoType.CYLINDER]).any()
    )
    # Only the regular reducer selects spatial extremes before testing the contact gap.
    pad_for_reduction = prune_triangles and not narrow.speculative

    @wp.func
    def triangle_is_separated(
        mesh_id: wp.uint64,
        face: int,
        mesh_pose: wp.transform,
        scale: wp.vec4,
        pose: wp.transform,
        kind: int,
        dims: wp.vec4,
        gap: float,
    ) -> bool:
        # Newton stores the barrel radius of a rounded cylinder in dims[2].
        if kind == GeoType.CYLINDER and dims[2] != 0.0:
            return False
        triangle, vertex = get_triangle_shape_from_mesh(mesh_id, wp.vec3(scale[0], scale[1], scale[2]), mesh_pose, face)
        center = wp.transform_get_translation(pose)
        if kind == GeoType.SPHERE:
            # Match Newton's sphere test before queuing the pair for the mixed GJK kernel.
            closest = closest_point_on_triangle(center, vertex, vertex + triangle.scale, vertex + triangle.auxiliary)
            return wp.length(center - closest) - dims[0] > gap + 1.0e-3
        a = vertex - center
        b, c = a + triangle.scale, a + triangle.auxiliary
        rotation = wp.transform_get_rotation(pose)
        if kind == GeoType.BOX:
            # Reject only if all three vertices lie beyond the same padded box face.
            p = wp.quat_rotate_inv(rotation, a)
            q = wp.quat_rotate_inv(rotation, b)
            r = wp.quat_rotate_inv(rotation, c)
            for i in range(wp.static(3)):
                limit = dims[i] + gap + 1.0e-3
                if wp.min(p[i], wp.min(q[i], r[i])) > limit or wp.max(p[i], wp.max(q[i], r[i])) < -limit:
                    return True
            return False
        point = wp.vec3(0.0)
        for _ in range(wp.static(2)):
            closest = closest_point_on_triangle(point, a, b, c)
            axis = wp.normalize(closest - point)
            local = wp.quat_rotate_inv(rotation, axis)
            extent = dims[1] * wp.abs(local[2])
            if kind == GeoType.CYLINDER:
                extent += dims[0] * wp.length(wp.vec2(local[0], local[1]))
            else:
                extent += dims[0]
            nearest = wp.min(wp.dot(a, axis), wp.min(wp.dot(b, axis), wp.dot(c, axis)))
            if nearest > extent + gap + 1.0e-3:
                return True
            # The centre direction can miss a separating axis near a wheel rim or capsule end.
            q = wp.quat_rotate_inv(rotation, closest)
            p = wp.vec3(0.0, 0.0, wp.clamp(q[2], -dims[1], dims[1]))
            if kind == GeoType.CYLINDER:
                radial = wp.vec3(q[0], q[1], 0.0)
                p += wp.normalize(radial) * wp.min(wp.length(radial), dims[0])
            point = wp.quat_rotate(rotation, p)
        return False

    @wp.kernel(enable_backward=False, module="unique")
    def query_mesh_pairs(
        types: wp.array[int],
        transforms: wp.array[wp.transform],
        sources: wp.array[wp.uint64],
        gaps: wp.array[float],
        data: wp.array[wp.vec4],
        radius: wp.array[float],
        lower: wp.array[wp.vec3],
        upper: wp.array[wp.vec3],
        interior: wp.array[wp.vec3],
        hf_index: wp.array[int],
        hf_data: wp.array[HeightfieldData],
        heights: wp.array[float],
        pairs: wp.array[wp.vec2i],
        count: wp.array[int],
        blocks: int,
        triangles: wp.array[wp.vec3i],
        num_triangles: wp.array[int],
    ):
        block, lane = wp.tid()
        # Newton's wide kernel already processed these pairs. Never emit them twice.
        if count[0] <= blocks // 8:
            return
        # Small primitives overlap few triangles. Give each lane an independent BVH traversal.
        for i in range(block * 32 + lane, count[0], blocks * 32):
            mesh, shape = pairs[i][0], pairs[i][1]
            if types[mesh] != GeoType.MESH:
                mesh, shape = shape, mesh
            mesh_id = sources[mesh]
            if mesh_id == wp.uint64(0):
                continue
            mesh_pose, pose = transforms[mesh], transforms[shape]
            scale, dims = data[mesh], data[shape]
            threshold = gaps[shape] + gaps[mesh] + dims[3] + scale[3]
            lo, hi, center = _compute_mesh_vs_convex_query_aabb(
                mesh, shape, mesh_pose, pose, types, data, sources, threshold, interior[shape]
            )
            if wp.static(pad_for_reduction) and types[shape] != GeoType.SPHERE:
                threshold = wp.max(threshold, wp.static(BETA_THRESHOLD) * wp.length(upper[mesh] - lower[mesh]))
            query = wp.mesh_query_aabb(mesh_id, lo, hi)
            face = int(0)
            while wp.mesh_query_aabb_next(query, face):
                if not _mesh_triangle_is_front_facing_local(mesh_id, center, face):
                    continue
                if wp.static(prune_triangles):
                    if triangle_is_separated(mesh_id, face, mesh_pose, scale, pose, types[shape], dims, threshold):
                        continue
                index = wp.atomic_add(num_triangles, 0, 1)
                if index < triangles.shape[0]:
                    triangles[index] = wp.vec3i(mesh, shape, face)

    narrow._midphase_narrow_kernel = query_mesh_pairs
    if prune_triangles:
        _schedule_terrain_queries(backend, meshes[0], kinds, triangle_is_separated)


def _schedule_terrain_queries(backend, mesh, kinds, triangle_is_separated):
    """Size the GJK launch for feet and wheels and use a terrain grid for large batches."""
    from newton._src.geometry.collision_core import _compute_mesh_vs_convex_query_aabb
    from newton._src.geometry.contact_reduction_global import BETA_THRESHOLD

    model, pipeline = backend.model, backend.collision_pipeline
    narrow = pipeline.narrow_phase
    pad_for_reduction = not narrow.speculative

    @wp.kernel(enable_backward=False, module="unique")
    def query_terrain(
        grid: _TerrainGrid,
        gaps: wp.array[float],
        types: wp.array[int],
        transforms: wp.array[wp.transform],
        sources: wp.array[wp.uint64],
        data: wp.array[wp.vec4],
        interior: wp.array[wp.vec3],
        pairs: wp.array[wp.vec2i],
        count: wp.array[int],
        wide_blocks: int,
        lower: wp.array[wp.vec3],
        upper: wp.array[wp.vec3],
        triangles: wp.array[wp.vec3i],
        num_triangles: wp.array[int],
    ):
        i, lane = wp.tid()
        if count[0] <= wide_blocks or i >= count[0]:
            return
        mesh, shape = pairs[i][0], pairs[i][1]
        if types[mesh] != GeoType.MESH:
            mesh, shape = shape, mesh
        mesh_id = sources[mesh]
        ground = wp.mesh_get(mesh_id)
        mesh_pose, pose = transforms[mesh], transforms[shape]
        scale, dims = data[mesh], data[shape]
        threshold = gaps[shape] + gaps[mesh] + dims[3] + scale[3]
        lo, hi, center = _compute_mesh_vs_convex_query_aabb(
            mesh, shape, mesh_pose, pose, types, data, sources, threshold, interior[shape]
        )
        if wp.static(pad_for_reduction) and types[shape] != GeoType.SPHERE:
            threshold = wp.max(threshold, wp.static(BETA_THRESHOLD) * wp.length(upper[mesh] - lower[mesh]))
        first, last = _cell(lo, grid), _cell(hi, grid)
        for x in range(first[0], last[0] + 1):
            for y in range(first[1], last[1] + 1):
                heights = grid.heights[x, y]
                if lo[2] > heights[1] or hi[2] < heights[0]:
                    continue
                tile = x * grid.heights.shape[1] + y
                for k in range(grid.offsets[tile] + lane, grid.offsets[tile + 1], 8):
                    face = grid.faces[k]
                    a = ground.points[ground.indices[3 * face]]
                    b = ground.points[ground.indices[3 * face + 1]]
                    c = ground.points[ground.indices[3 * face + 2]]
                    # Visit a triangle spanning multiple cells only in the first cell of the overlap.
                    start = wp.max(lo, wp.min(a, wp.min(b, c)))
                    end = wp.min(hi, wp.max(a, wp.max(b, c)))
                    if start[0] > end[0] or start[1] > end[1] or start[2] > end[2]:
                        continue
                    owner = _cell(start, grid)
                    if owner[0] != x or owner[1] != y or wp.dot(wp.cross(b - a, c - a), center - a) < 0.0:
                        continue
                    if triangle_is_separated(mesh_id, face, mesh_pose, scale, pose, types[shape], dims, threshold):
                        continue
                    index = wp.atomic_add(num_triangles, 0, 1)
                    if index < triangles.shape[0]:
                        triangles[index] = wp.vec3i(mesh, shape, face)

    # Go2 feet and Go2W wheels each overlap about five triangles during early training.
    # Give long GJK/MPR queries separate lanes without changing BVH tiles or contact capacity.
    threads = narrow.total_num_threads
    feet = max(np.count_nonzero(kinds == GeoType.SPHERE), np.count_nonzero(kinds == GeoType.CYLINDER))
    batches = math.ceil(6 * feet / threads)
    narrow.total_num_threads = threads * min(4, max(1, batches))

    if GeoType.BOX in kinds and (GeoType.SPHERE in kinds or GeoType.CYLINDER in kinds):
        # Newton clears this scene's reducer between mesh traversal and triangle contact generation.
        reducer = narrow.global_contact_reducer
        clear_active = reducer.clear_active
        # Wheel contacts use iterative GJK/MPR. Group more of these long queries in each tile.
        wheels = GeoType.CYLINDER in kinds and GeoType.SPHERE not in kinds
        width = 1024 if wheels else 256
        blocks = max(1, narrow.total_num_threads // width)
        inputs = [model.shape_type, narrow.triangle_pairs, narrow.triangle_pairs_count, blocks]

        launch = getattr(narrow, "_launch_custom_write", None)
        can_bind_gap = launch is not None and launch == getattr(narrow, "_launch_with_prepared_counters", None)
        grid = _terrain_grid(model, mesh) if not narrow.speculative or can_bind_gap else None
        if grid is not None:
            # The wide launch still handles small batches. Replace only the many-pair traversal.
            narrow._midphase_narrow_kernel = None
            if wheels and getattr(narrow, "mesh_triangle_block_dim", None) == 32:
                narrow.mesh_triangle_block_dim = 128
            gaps = model.shape_gap
            terrain_inputs = [
                model.shape_type,
                pipeline.geom_transform,
                model.shape_source_ptr,
                pipeline.geom_data,
                model._shape_interior_point,
                narrow.shape_pairs_mesh,
                narrow.shape_pairs_mesh_count,
                narrow.num_tile_blocks,
                model.shape_collision_aabb_lower,
                model.shape_collision_aabb_upper,
                narrow.triangle_pairs,
                narrow.triangle_pairs_count,
            ]
            if narrow.speculative:
                # Newton passes velocity-expanded gaps for prediction, but base gaps at dt=0.
                def launch_with_gap(**kwargs):
                    nonlocal gaps
                    gaps = kwargs["shape_gap"]
                    return launch(**kwargs)

                narrow._launch_with_prepared_counters = narrow._launch_custom_write = launch_with_gap

        def clear_and_group():
            clear_active()
            if grid is not None:
                # A single terrain mesh yields at most one pair per shape.
                wp.launch(
                    query_terrain,
                    dim=(len(kinds), 8),
                    block_dim=128,
                    inputs=[grid, gaps, *terrain_inputs],
                    device=reducer.device,
                    record_tape=False,
                )
            wp.launch_tiled(
                _group_triangles, dim=blocks, block_dim=width, inputs=inputs, device=reducer.device, record_tape=False
            )

        reducer.clear_active = clear_and_group
