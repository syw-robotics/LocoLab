"""Check task selection and first-episode scoring on CPU."""

import argparse
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import torch
from locolab.entrypoints.common.cli import add_play_args
from locolab.entrypoints.common.playback import evaluate_policy, resolve_play_config


@pytest.mark.parametrize("agent", ["z_rl_cfg_entry_point", "rsl_rl_cfg_entry_point"])
def test_training_and_play_configs(agent):
    parser = argparse.ArgumentParser()
    add_play_args(parser, agent_default=agent)
    task = "Velocity-Flat-Go2"
    args = parser.parse_args(["--task", task, "--evaluate"])
    play, _ = resolve_play_config(args, [])
    assert args.task == f"{task}-Play"
    assert play.scene.num_envs == 10
    assert play.commands.base_velocity.debug_vis
    assert not play.observations.policy.enable_corruption

    args = parser.parse_args(["--task", args.task, "--train_env_cfg", "--num_envs", "3"])
    train, _ = resolve_play_config(args, ["env.episode_length_s=3.5"])
    assert args.task == task
    assert train.scene.num_envs == 3 and train.episode_length_s == 3.5
    assert not train.commands.base_velocity.debug_vis
    assert train.observations.policy.enable_corruption


def test_tracking_evaluation_needs_a_finite_episode_before_launch():
    parser = argparse.ArgumentParser()
    add_play_args(parser, agent_default="z_rl_cfg_entry_point")
    args = parser.parse_args(["--task", "Tracking-Flat-G1", "--evaluate"])
    with pytest.raises(ValueError, match="--train_env_cfg"):
        resolve_play_config(args, [])
    play, _ = resolve_play_config(args, ["env.episode_length_s=2.0"])
    assert play.episode_length_s == 2.0
    args.train_env_cfg = True
    train, _ = resolve_play_config(args, [])
    assert train.episode_length_s == 10.0


def test_first_episode_scores_use_each_groups_clock_and_ignore_autoresets(capsys):
    def group(dt):
        return SimpleNamespace(
            step_dt=dt,
            max_episode_length=2,
            common_step_counter=7,
            _termination_names=["fall"],
            _time_limit="timeout",
            transition=SimpleNamespace(termination_terms=SimpleNamespace(torch=torch.zeros(1, 1, dtype=torch.bool))),
        )

    fast, slow = group(0.02), group(0.04)
    task = SimpleNamespace(
        native_execution=True,
        device="cpu",
        num_envs=2,
        groups={"fast": fast, "slow": slow},
        rows={"fast": slice(0, 1), "slow": slice(1, 2)},
    )

    def step(actions):
        fast.common_step_counter += 1
        slow.common_step_counter += 1
        first = fast.common_step_counter == 8
        fast.transition.termination_terms.torch.fill_(first)
        reward = torch.tensor([2.0, 1.0] if first else [99.0, 3.0])
        return None, reward, torch.tensor([True, not first]), {}

    env = SimpleNamespace(unwrapped=task, step=step, reset=lambda: (None, {}), close=Mock())
    policy = Mock()
    evaluate_policy(env, policy)
    output = capsys.readouterr().out
    assert "2 episodes, mean reward 3.000, mean duration 0.050 s" in output
    assert "fall: 50.00%" in output and "timeout: 50.00%" in output
    assert policy.reset.call_count == 2
    env.close.assert_called_once()


def test_unbounded_play_config_exits_before_stepping():
    task = SimpleNamespace(cfg=SimpleNamespace(), termination_manager=Mock(), max_episode_length=50_000_000_000)
    env = SimpleNamespace(unwrapped=task, close=Mock())
    with pytest.raises(ValueError, match="--train_env_cfg"):
        evaluate_policy(env, Mock())
    env.close.assert_called_once()
