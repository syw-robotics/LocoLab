"""Ceiling geometry stays visible to physics while terrain scans see the floor."""

from argparse import Namespace

import numpy as np
import pytest
import torch
import trimesh
import warp as wp
from locolab.utils.terrains import TerrainGenerator, TerrainGeneratorCfg
from locolab.utils.terrains.ceiling import build_ceiling_map, scan_clearance
from locolab.utils.terrains.locolab_terrains import MeshRandomCeilingObstaclesTerrainCfg
from locolab.utils.terrains.terrain_generator import _make_terrain_seam, _merge_terrain_meshes

from isaaclab.terrains.trimesh.utils import make_plane


def test_ceiling_cache_and_clearance(tmp_path):
    cfg = TerrainGeneratorCfg(
        size=(8.0, 8.0),
        seed=42,
        use_cache=True,
        cache_dir=str(tmp_path),
        sub_terrains={
            "beam": MeshRandomCeilingObstaclesTerrainCfg(
                block_num_range=(1, 1), block_width_range=(1.0, 1.0), clearance_height_range=(0.4, 0.4)
            ),
        },
    )
    original = TerrainGenerator(cfg, device="cpu").terrain_mesh
    mesh = TerrainGenerator(cfg, device="cpu").terrain_mesh
    mask = mesh.face_attributes["is_ceiling"]
    assert mask.sum() == 12
    np.testing.assert_array_equal(mask, original.face_attributes["is_ceiling"])
    np.testing.assert_allclose(mesh.triangles[mask], original.triangles[mask], atol=1e-7)
    grid = build_ceiling_map(mesh, mask, "cpu")
    x, y = mesh.triangles[mask].mean(axis=(0, 1))[:2]
    hits = wp.array([[(x, y, 0.0), (x, y, 0.1), (0, 0, 0), (np.inf,) * 3]], dtype=wp.vec3, device="cpu")
    torch.testing.assert_close(scan_clearance(hits, grid, 0.8), torch.tensor([[0.4, 0.3, 0.8, 0.8]]))
    torch.testing.assert_close(scan_clearance(hits, None, 0.8), torch.full((1, 4), 0.8))


def test_beam_at_tile_boundary_leaves_the_entrance_open():
    floor = make_plane((4.0, 4.0), height=0.0, center_zero=False)
    beam = trimesh.creation.box((1.0, 4.0, 0.2)).apply_translation((3.5, 2.0, 0.9))
    beam.face_attributes["is_ceiling"] = np.ones(len(beam.faces), dtype=bool)
    tile = _merge_terrain_meshes([floor, beam])
    next_tile = floor.copy().apply_translation((4.0, 0.0, 0.0))
    assert _make_terrain_seam(tile, next_tile, 0, 4.0) is None


def _course(difficulty, cfg):
    floor = make_plane(cfg.size, height=0.0, center_zero=False)
    step = trimesh.creation.box((2.0, 4.0, 0.03)).apply_translation((5.0, 4.0, 0.015))
    beam = trimesh.creation.box((4.0, 4.0, 0.2)).apply_translation((4.0, 4.0, 0.9))
    beam.face_attributes["is_ceiling"] = np.ones(len(beam.faces), dtype=bool)
    return [floor, step, beam], np.array([4.0, 4.0, 0.0])


def _open_course(difficulty, cfg):
    meshes, origin = _course(difficulty, cfg)
    return meshes[:2], origin


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Newton CUDA graph replay")
@pytest.mark.parametrize(("backend", "course"), [("mdp2", _course), ("torch", _course), ("mdp2", _open_course)])
def test_ground_scanners_and_clearance(backend, course):
    import locolab.tasks  # noqa: F401
    from locolab.tasks.manager_based.locomotion.velocity import mdp
    from locolab.utils.mdp2.backend import make_mdp_env

    from isaaclab.app import launch_simulation
    from isaaclab.managers import ObservationTermCfg, SceneEntityCfg
    from isaaclab.sensors import patterns
    from isaaclab.terrains import SubTerrainBaseCfg

    from isaaclab_tasks.utils.hydra import resolve_task_config

    task = "Velocity-Rough-Go2"
    cfg, _ = resolve_task_config(
        task, "z_rl_cfg_entry_point", overrides=["env.scene.num_envs=8", "physics=newton_steel"]
    )
    cfg.scene.terrain.terrain_generator = TerrainGeneratorCfg(
        size=(8.0, 8.0), border_width=1.0, sub_terrains={"beam": SubTerrainBaseCfg(function=course)}
    )
    scan = cfg.scene.height_scanner
    cfg.scene.full_scan = scan.copy()
    feet = ("FL_foot", "FR_foot", "RL_foot", "RR_foot")
    for foot in feet:
        setattr(
            cfg.scene,
            f"{foot}_height_scanner",
            scan.replace(
                prim_path=f"{{ENV_REGEX_NS}}/Robot/{foot}",
                pattern_cfg=patterns.GridPatternCfg(resolution=0.05, size=[0.05, 0.05]),
            ),
        )
    params = {"sensor_cfg": SceneEntityCfg("height_scanner"), "max_clearance": 1.2}
    cfg.observations.critic.clearance = ObservationTermCfg(func=mdp.ceiling_clearance, params=params)
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        runner = make_mdp_env(task, cfg, backend)
        env = runner.unwrapped
        try:
            env.reset(seed=42)
            actions = torch.zeros(env.action_space.shape, device=env.device)
            for step in range(4):
                if step == 2:
                    env.episode_length_buf[::2] = env.max_episode_length - 1
                obs, *_ = env.step(actions)
                expected = mdp.ceiling_clearance(env, **params)
                hits = env.scene["height_scanner"].data.ray_hits_w.torch
                if course is _course:
                    torch.testing.assert_close(expected, 0.8 - (hits[..., 0] > 0) * 0.03)
                else:
                    torch.testing.assert_close(expected, torch.full_like(expected, 1.2))
                torch.testing.assert_close(obs["critic"][:, -expected.shape[1] :], expected)
            if backend == "mdp2":
                assert env.is_captured
            for name in ("height_scanner", *(f"{foot}_height_scanner" for foot in feet)):
                sensor = env.scene[name]
                hits = sensor.data.ray_hits_w.torch
                torch.testing.assert_close(hits[..., 2], (hits[..., 0] > 0) * 0.03)
            if course is _course:
                assert (env.scene["full_scan"].data.ray_hits_w.torch[..., 2] - 1.0).abs().max() < 1e-5
            else:
                assert env.scene.terrain.ground_mesh is None and env.scene.terrain.ceiling_map is None
        finally:
            runner.close()
