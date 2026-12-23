"""Exercise the G1 managers and Z-RL checkpoint I/O without running physics."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import torch
from z_rl.runners import OnPolicyRunner

from isaaclab.managers import CommandManager, CurriculumManager, EventManager

from locolab.entrypoints.z_rl.train import _configure_curriculum_checkpoint
from locolab.tasks.manager_based.locomotion.velocity.config.unitree_g1.flat_env_cfg import G1FlatEnvCfg


def _g1_runner(resume_path=None, *, cfg=None):
    cfg = cfg or G1FlatEnvCfg()
    env = SimpleNamespace(
        num_envs=4, device="cpu", scene={"robot": Mock()}, sim=Mock(), common_step_counter=0,
        max_episode_length=1000, max_episode_length_s=20,
    )
    env.command_manager = CommandManager(cfg.commands, env)
    cfg.events.assistive_force.params["asset_cfg"].body_names = None
    events = {
        "push_robot_by_setting_velocity": cfg.events.push_robot_by_setting_velocity,
        "assistive_force": cfg.events.assistive_force,
    }
    env.event_manager = EventManager(events, env)
    env.curriculum_manager = CurriculumManager(cfg.curriculum, env)
    env.reward_manager = SimpleNamespace(
        get_term_cfg=lambda _: SimpleNamespace(weight=1.0),
        _episode_sums={name: torch.full((4,), 20.0) for name in ("track_lin_vel_xy_exp", "track_ang_vel_z_exp")},
    )
    env.reset = Mock(side_effect=env.command_manager.reset)
    runner = OnPolicyRunner.__new__(OnPolicyRunner)
    runner.alg = Mock()
    runner.alg.save.return_value = {}
    runner.logger = Mock()
    runner.current_learning_iteration = 42
    runner.checkpoint_infos = {"teacher_checkpoint": "teacher.pt"}
    if resume_path is not None:
        runner.load(resume_path)
    _configure_curriculum_checkpoint(runner, env, resume=resume_path is not None, mdp_backend="torch")
    return runner, env


@pytest.mark.parametrize("steps", [6000, 12000])
def test_resume_g1_curriculum(tmp_path, steps):
    path = tmp_path / "model.pt"
    runner, env = _g1_runner()
    env.common_step_counter = steps
    env.curriculum_manager.compute()
    runner.save(path, infos={"extra": 123})

    resumed, restored = _g1_runner(path)
    assert restored.common_step_counter == steps
    ranges = restored.command_manager.get_term("base_velocity").cfg.ranges
    assert ranges.lin_vel_x == pytest.approx((-0.5, 0.6))
    assert ranges.lin_vel_y == pytest.approx((-0.3, 0.3))
    assert ranges.ang_vel_z == pytest.approx((-0.6, 0.6))
    push = restored.event_manager.get_term_cfg("push_robot_by_setting_velocity")
    for axis in ("x", "y"):
        assert push.params["velocity_range"][axis] == pytest.approx((-0.2, 0.2))
    restored.reset.assert_called_once()
    forces = restored.event_manager.get_term_cfg("assistive_force").func._forces
    if steps == 12000:
        assert forces is None
    else:
        assert (forces.numpy()[:, 0, 2] == 150.0).all()
    assert resumed.checkpoint_infos["teacher_checkpoint"] == "teacher.pt"
    assert resumed.checkpoint_infos["extra"] == 123


@pytest.mark.parametrize("disable_all", [False, True])
def test_disabled_terms_do_not_restore_or_carry_over(tmp_path, disable_all):
    path = tmp_path / "model.pt"
    runner, env = _g1_runner()
    env.common_step_counter = 6000
    env.curriculum_manager.compute()
    runner.save(path)

    cfg = G1FlatEnvCfg()
    cfg.curriculum.push_robot_levels.resume = False
    if disable_all:
        cfg.curriculum.lin_vel_cmd_levels.resume = False
        cfg.curriculum.ang_vel_cmd_levels.resume = False
    resumed, restored = _g1_runner(path, cfg=cfg)
    push = restored.event_manager.get_term_cfg("push_robot_by_setting_velocity")
    assert push.params["velocity_range"] == {"x": (-0.1, 0.1), "y": (-0.1, 0.1)}
    resumed.save(path)
    infos = torch.load(path, weights_only=True)["infos"]
    if disable_all:
        restored.reset.assert_not_called()
        assert "curriculum" not in infos
    else:
        assert restored.common_step_counter == 6000
        assert restored.command_manager.get_term("base_velocity").cfg.ranges.lin_vel_x[1] == pytest.approx(0.6)
        assert "events.push_robot_by_setting_velocity.params.velocity_range" not in infos["curriculum"]


def test_legacy_checkpoint_keeps_initial_curriculum(tmp_path):
    path = tmp_path / "legacy.pt"
    torch.save({"iter": 1999, "infos": None}, path)
    runner, env = _g1_runner(path)
    assert runner.current_learning_iteration == 1999
    assert env.common_step_counter == 0
    env.reset.assert_not_called()
    env.common_step_counter = 24
    runner.save(path)
    assert torch.load(path, weights_only=True)["infos"]["curriculum"]["common_step_counter"] == 24


def test_no_curriculum_leaves_runner_unchanged():
    env = SimpleNamespace(sim=Mock())
    env.curriculum_manager = CurriculumManager(None, env)
    runner = Mock()
    save = runner.save
    _configure_curriculum_checkpoint(runner, env, resume=True, mdp_backend="torch")
    assert runner.save is save


def test_g1_between_curriculum_updates():
    _, env = _g1_runner()
    env.common_step_counter = env.max_episode_length - 1
    env.reward_manager.get_term_cfg = Mock()
    env.curriculum_manager.compute()
    env.reward_manager.get_term_cfg.assert_not_called()
    logs = env.curriculum_manager.reset()
    assert logs["Curriculum/lin_vel_cmd_levels"].item() == pytest.approx(0.5)
    assert logs["Curriculum/ang_vel_cmd_levels"].item() == pytest.approx(0.5)
    assert logs["Curriculum/push_robot_levels"].item() == pytest.approx(0.1)
