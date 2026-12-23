"""Analytic PPO rollouts for groups that advance on different ticks."""

from types import SimpleNamespace

import pytest
import torch
from locolab.utils.mdp2.z_rl.split_runner import finish_rollout, group_schedule, split_collectors
from tensordict import TensorDict
from z_rl.algorithms import PPO
from z_rl.storage import RolloutStorage


class _Value:
    def __call__(self, obs):
        return obs["policy"]

    def reset(self, dones=None, hidden_state=None):
        pass

    def get_hidden_state(self):
        return None


@pytest.mark.parametrize("periods", [{"other": 2}, {"slow": 3}, {"slow": 0}, {"slow": 1.5}, {"slow": True}])
def test_invalid_group_periods(periods):
    with pytest.raises(ValueError, match="group_periods|group period"):
        group_schedule({"slow": None}, periods, 4)


@pytest.mark.parametrize("per_minibatch", [False, True])
def test_split_ppo_returns(per_minibatch):
    groups = {"fast": SimpleNamespace(num_envs=2), "slow": SimpleNamespace(num_envs=1)}
    rows = {"fast": slice(0, 2), "slow": slice(2, 3)}
    schedule = group_schedule(groups, {"slow": 2}, 4)
    assert schedule == [("fast", "slow"), ("fast",)] * 2
    obs = TensorDict({"policy": torch.tensor([[2.0], [4.0], [8.0]])}, batch_size=[3])
    alg = object.__new__(PPO)
    alg.actor = alg.critic = _Value()
    alg.gamma, alg.lam, alg.device = 0.5, 1.0, "cpu"
    alg.normalize_advantage_per_mini_batch = per_minibatch
    alg.storage = RolloutStorage("rl", 3, 4, obs, [1])
    alg.num_mini_batches = 2
    collectors = split_collectors(alg, groups, {"fast": 8, "slow": 2})
    for tick, active in enumerate(schedule):
        for name in active:
            group = collectors[name]
            tr = group.transition
            tr.observations = obs[rows[name]]
            tr.values = tr.observations["policy"]
            tr.actions = torch.full_like(tr.values, tick)
            tr.actions_log_prob = tr.actions[:, 0]
            tr.distribution_params = (tr.actions, tr.values)
            # Fast world 0 terminates on tick 1. Slow world 0 times out on tick 0.
            done = torch.tensor([tick == 1, False] if name == "fast" else [tick == 0])
            group.process_env_step(
                tr.observations, torch.ones_like(done).float(), done, {"time_outs": done & (name == "slow")}
            )
    finish_rollout(alg, collectors, obs, rows)
    batch = alg.storage
    assert batch.observations.batch_size == (1, 10)
    assert batch.actions.flatten().tolist() == [0, 0, 1, 1, 2, 2, 3, 3, 0, 2]
    torch.testing.assert_close(batch.distribution_params[0], batch.actions)
    torch.testing.assert_close(batch.distribution_params[1], batch.values)
    # Each return uses only the next real transition of that world, with a separate bootstrap at the horizon.
    expected = torch.tensor([1.5, 2.125, 1.0, 2.25, 2.0, 2.5, 2.0, 3.0, 5.0, 5.0])
    torch.testing.assert_close(batch.returns.flatten(), expected)
    advantages = expected - batch.values.flatten()
    if not per_minibatch:
        advantages = (advantages - advantages.mean()) / (advantages.std() + 1e-8)
    torch.testing.assert_close(batch.advantages.flatten(), advantages)
    assert all(group.storage.step == 0 for group in collectors.values())

    # A new rollout must refresh the data without invalidating the captured PPO graph.
    previous = batch.distribution_params
    collectors["slow"].storage.distribution_params[0].fill_(42)
    finish_rollout(alg, collectors, obs, rows)
    for old, new in zip(previous, batch.distribution_params):
        assert old.data_ptr() == new.data_ptr()
    assert batch.distribution_params[0][0, -2:].tolist() == [[42.0], [42.0]]


def test_auto_periods_follow_control_rate_and_allow_sampling_override():
    groups = {name: SimpleNamespace(cfg=SimpleNamespace(decimation=steps)) for name, steps in (("a", 4), ("b", 8))}
    assert group_schedule(groups, None, 4) == [("a", "b"), ("a",)] * 2
    assert group_schedule(groups, {}, 4) == [("a", "b")] * 4
    assert group_schedule(groups, {"a": 2}, 4) == [("a", "b"), ("b",)] * 2
