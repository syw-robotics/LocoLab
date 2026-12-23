"""Check the terrain mesh and ordered reset routes used by continuous playback."""

import numpy as np

from locolab.utils.terrains.continuous_terrain import CONTINUOUS_EVAL_TERRAIN_CFG, ContinuousTerrainGenerator


def test_continuous_map_is_reproducible_and_keeps_routes_fixed():
    cfg = CONTINUOUS_EVAL_TERRAIN_CFG
    first = ContinuousTerrainGenerator(cfg)
    repeat = ContinuousTerrainGenerator(cfg)
    different = ContinuousTerrainGenerator(cfg.replace(seed=cfg.seed + 1))

    assert first.tiles == repeat.tiles
    assert first.tiles != different.tiles
    np.testing.assert_array_equal(first.terrain_mesh.vertices, repeat.terrain_mesh.vertices)
    np.testing.assert_array_equal(first.terrain_origins, different.terrain_origins)

    starts = first.terrain_origins[0]
    targets = first.flat_patches["route"][0].numpy()
    np.testing.assert_array_equal(starts, [[-10, -10, 0], [-10, -2, 0], [-10, 6, 0]])
    route_points = np.concatenate((starts[:, None], targets), axis=1)
    np.testing.assert_allclose(np.linalg.norm(np.diff(route_points[..., :2], axis=1), axis=-1), 4.0)
    assert np.all(targets[:, 1, 2] > 0.4)
    assert np.all(targets[:, -1, 2] == 0.0)
    np.testing.assert_array_equal(targets[2, 2, :2] - targets[2, 1, :2], [0.0, 4.0])


def test_continuous_map_has_no_internal_mesh_boundary():
    mesh = ContinuousTerrainGenerator(CONTINUOUS_EVAL_TERRAIN_CFG).terrain_mesh
    np.testing.assert_array_equal(mesh.bounds[:, :2], [[-16, -16], [16, 16]])
    counts = np.bincount(mesh.edges_unique_inverse)
    assert counts.max() == 2
    boundary = mesh.vertices[mesh.edges_unique[counts == 1], :2]
    assert len(boundary) > 0
    assert np.isclose(np.abs(boundary), 16.0).all(axis=1).any(axis=1).all()
    assert np.all(mesh.area_faces > 0.0)
    assert mesh.body_count == 1
