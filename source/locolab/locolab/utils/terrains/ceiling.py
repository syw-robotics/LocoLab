"""Static overhead surfaces sampled at the ground scanner's world coordinates."""

import numpy as np
import warp as wp

from isaaclab.utils.warp import convert_to_warp_mesh

from locolab.utils.warp.kernels import launch_warp_on_torch_stream

# Five-centimetre cells, independent of the scanner's sampling pattern.
_CELLS_PER_METER = 20.0


@wp.kernel(enable_backward=False)
def _underside(mesh: wp.uint64, x0: int, y0: int, z0: float, heights: wp.array2d(dtype=float)):
    i, j = wp.tid()
    x = (float(i + x0) + 0.5) / _CELLS_PER_METER
    y = (float(j + y0) + 0.5) / _CELLS_PER_METER
    hit = wp.mesh_query_ray(mesh, wp.vec3(x, y, z0), wp.vec3(0.0, 0.0, 1.0), 1.0e6)
    heights[i, j] = wp.where(hit.result, z0 + hit.t, wp.inf)


def build_ceiling_map(mesh, mask, device):
    """Rasterize the lowest tagged underside once, after centering the terrain."""
    vertices, faces = np.unique(mesh.faces[mask], return_inverse=True)
    points = mesh.vertices[vertices]
    ceiling = convert_to_warp_mesh(points, faces, device)
    lower = np.floor(points[:, :2].min(axis=0) * _CELLS_PER_METER).astype(int)
    upper = np.ceil(points[:, :2].max(axis=0) * _CELLS_PER_METER).astype(int)
    heights = wp.empty(tuple(map(int, upper - lower)), dtype=float, device=device)
    x0, y0 = map(int, lower)
    wp.launch(
        _underside,
        dim=heights.shape,
        inputs=[ceiling.id, x0, y0, float(points[:, 2].min() - 1.0), heights],
        device=device,
    )
    return heights, x0, y0


@wp.func
def clearance(
    world: int,
    ray: int,
    ray_hits_w: wp.array2d(dtype=wp.vec3),
    heights: wp.array2d(dtype=float),
    x0: int,
    y0: int,
    max_clearance: float,
):
    hit = ray_hits_w[world, ray]
    if not wp.isfinite(hit[2]):
        return max_clearance
    i = int(wp.floor(hit[0] * _CELLS_PER_METER)) - x0
    j = int(wp.floor(hit[1] * _CELLS_PER_METER)) - y0
    if i < 0 or j < 0 or i >= heights.shape[0] or j >= heights.shape[1]:
        return max_clearance
    return wp.clamp(heights[i, j] - hit[2], 0.0, max_clearance)


@wp.kernel(enable_backward=False)
def _scan(
    hits: wp.array2d(dtype=wp.vec3),
    heights: wp.array2d(dtype=float),
    x0: int,
    y0: int,
    limit: float,
    result: wp.array2d(dtype=float),
):
    w, r = wp.tid()
    result[w, r] = clearance(w, r, hits, heights, x0, y0, limit)


def scan_clearance(hits, ceiling_map, limit):
    if ceiling_map is None:
        return wp.to_torch(wp.full(hits.shape, limit, dtype=float, device=hits.device))
    result = wp.empty(hits.shape, dtype=float, device=hits.device)
    launch_warp_on_torch_stream(_scan, dim=hits.shape, inputs=[hits, *ceiling_map, limit, result], device=hits.device)
    return wp.to_torch(result)
