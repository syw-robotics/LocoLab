"""PATR scores completed traversals and preserves home progress during reassignment."""

from types import SimpleNamespace

import pytest
import torch
from locolab.tasks.manager_based.locomotion.velocity.mdp.curriculums import terrain_levels, terrain_levels_patr
from locolab.utils.terrains import TerrainImporter

from isaaclab.managers import CurriculumTermCfg


class Terrain(SimpleNamespace):
    assign_env_origins = TerrainImporter.assign_env_origins


class Scene(SimpleNamespace):
    def __getitem__(self, name):
        return getattr(self, name)


@pytest.fixture
def patr():
    terrain = Terrain(
        cfg=SimpleNamespace(
            terrain_generator=SimpleNamespace(curriculum=True, size=(8.0, 8.0), sub_terrains={"easy": 0, "hard": 1})
        ),
        terrain_origin_indices=torch.tensor([[0, 0, 1], [0, 0, 1]]),
        terrain_origins=torch.arange(18).float().reshape(2, 3, 3),
        terrain_levels=torch.ones(5, dtype=torch.long),
        terrain_types=torch.tensor([0, 0, 1, 2, 2]),
        env_origins=torch.empty(5, 3),
        env_terrain_indices=torch.empty(5, dtype=torch.long),
    )
    terrain.assign_env_origins(slice(None), terrain.terrain_levels, terrain.terrain_types)
    position = terrain.env_origins.clone()
    command = torch.tensor([[1.0, 0.0, 0.0]]).repeat(5, 1)
    robot = SimpleNamespace(data=SimpleNamespace(root_pos_w=SimpleNamespace(torch=position)))
    env = SimpleNamespace(
        scene=Scene(terrain=terrain, robot=robot, env_origins=terrain.env_origins),
        command_manager=SimpleNamespace(get_command=lambda _: command),
        reset_buf=torch.zeros(5, dtype=torch.bool),
        episode_length_buf=torch.zeros(5, dtype=torch.long),
        max_episode_length=500,
        max_episode_length_s=10.0,
        common_step_counter=0,
    )
    term = terrain_levels_patr(CurriculumTermCfg(func=terrain_levels_patr), env)
    return env, terrain, position, command, term


def test_terrain_level_logs_follow_current_columns(patr):
    env, terrain, *_ = patr
    terrain.update_env_origins = lambda *args: None
    terrain.terrain_levels[:] = torch.tensor([0, 0, 1, 1, 1])
    assert terrain_levels(env, [0], log_by_terrain_type=True) == pytest.approx({"all": 0.6, "easy": 1 / 3, "hard": 1.0})
    terrain.env_terrain_indices[0] = 1
    assert terrain_levels(env, [0], log_by_terrain_type=True) == pytest.approx({"all": 0.6, "easy": 0.5, "hard": 2 / 3})
    terrain.env_terrain_indices.zero_()
    with pytest.raises(ValueError, match='No environments of terrain "hard"'):
        terrain_levels(env, [0], log_by_terrain_type=True)


def test_patr_initial_reset_and_neutral_episode(patr):
    env, terrain, position, command, term = patr
    log = term(env, slice(None), log_by_terrain_type=True, min_episodes=1)
    assert log["all"] == 0
    assert log["success_rate/easy"] == 0

    position.copy_(terrain.env_origins)
    env.episode_length_buf.fill_(1)
    env.reset_buf[:2] = True
    command[:2] = 0
    position[2:, 0] += 6.0
    term(env, slice(None), min_episodes=1)
    assert not term._episodes.any()
    torch.testing.assert_close(terrain.terrain_levels, torch.zeros(5, dtype=torch.long))


def test_patr_uses_destination_level_and_preserves_guest_home_level(patr, monkeypatch):
    env, terrain, position, _, term = patr
    monkeypatch.setattr(torch, "rand_like", torch.zeros_like)
    monkeypatch.setattr(torch, "randint_like", lambda values, _: torch.ones_like(values))
    term(env, slice(None))

    def finish(ids, distances, alpha=0.4):
        env.episode_length_buf[ids] = 500
        env.reset_buf[ids] = True
        position[ids] = terrain.env_origins[ids]
        position[ids, 1] += torch.tensor(distances)
        return term(env, ids, log_by_terrain_type=True, min_episodes=1, alpha=alpha)

    log = finish([0, 1, 2, 3, 4], [6.0, 6.0, 6.0, 6.0, 0.0])
    assert log["success_rate/easy"] == 0.5
    assert log["reallocated_fraction"] == 0

    log = finish([0, 1, 2, 4], [6.0, 6.0, 6.0, 6.0])
    assert log["success_rate/easy"] == 1.0
    assert log["success_rate/hard"] == pytest.approx(1 / 3)
    assert log["reallocated_fraction"] == pytest.approx(3 / 5)
    assert log["hard"] == 1.0
    torch.testing.assert_close(terrain.env_terrain_indices, torch.ones(5, dtype=torch.long))
    torch.testing.assert_close(terrain.env_origins[:3], terrain.terrain_origins[1, 2].expand(3, 3))

    log = finish([0], [0.0], alpha=1.0)
    assert log["home/easy"] == 1.0
    assert log["reallocated_fraction"] == pytest.approx(2 / 5)
    assert terrain.terrain_types[0] == 0
    assert terrain.terrain_levels[0] == 1
    assert terrain.env_terrain_indices[0] == 0


def test_patr_weights_terrain_instances_equally_and_ages_sparse_data(patr):
    env, terrain, position, _, term = patr
    term(env, slice(None))
    env.reset_buf.fill_(True)
    env.episode_length_buf.fill_(500)
    position.copy_(terrain.env_origins)
    position[:2, 0] += 6.0
    term(env, [0, 1])

    env.common_step_counter += env.max_episode_length
    log = term(env, [2], log_by_terrain_type=True, stats_decay=0.75, min_episodes=1)
    # At level 0, the two tiles have 1.5 successful and 1 failed effective episodes, respectively.
    assert log["success_rate/easy"] == 0.25

    env.common_step_counter += 2 * env.max_episode_length
    log = term(env, [2], log_by_terrain_type=True, stats_decay=0.75, min_episodes=1)
    assert log["success_rate/easy"] == 0.0
