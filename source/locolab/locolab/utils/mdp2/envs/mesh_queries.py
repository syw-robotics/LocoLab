"""Newton mesh queries for large batches of primitive colliders on rough terrain."""

import math

import numpy as np
import warp as wp
from newton import GeoType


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
    prune_triangles = (
        narrow.reduce_contacts
        and not narrow.speculative
        and bool(np.isin(kinds, [GeoType.CAPSULE, GeoType.CYLINDER]).any())
    )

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
        if kind != GeoType.CAPSULE and (kind != GeoType.CYLINDER or dims[2] != 0.0):
            return False
        triangle, vertex = get_triangle_shape_from_mesh(mesh_id, wp.vec3(scale[0], scale[1], scale[2]), mesh_pose, face)
        a = vertex - wp.transform_get_translation(pose)
        b, c = a + triangle.scale, a + triangle.auxiliary
        rotation = wp.transform_get_rotation(pose)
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
            if wp.static(prune_triangles):
                # Newton selects spatial extremes before checking the final contact gap.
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
        # Go2W reaches about five triangle pairs per cylinder during early training.
        # Give long GJK/MPR queries separate lanes without changing BVH tiles or contact capacity.
        threads = narrow.total_num_threads
        batches = math.ceil(6 * np.count_nonzero(kinds == GeoType.CYLINDER) / threads)
        narrow.total_num_threads = threads * min(4, max(1, batches))
