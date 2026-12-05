"""Compare Warp terms with their manager references at the same point in a real Newton step."""

import os
from argparse import Namespace

import gymnasium as gym
import pytest
import torch
import warp as wp
from isaaclab_experimental import mdp2
from locolab.utils.mdp2.backend import make_mdp_env
from locolab.utils.mdp2.conversion import warp_for
from locolab.utils.mdp2.env import ManagerTaskMDP2Env

from isaaclab.app import launch_simulation
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.managers import ObservationManager, RewardTermCfg

from isaaclab_tasks.utils.hydra import resolve_task_config


def _first_joint_speed(env):
    return env.scene["robot"].data.joint_vel.torch[:, 0]


@warp_for(_first_joint_speed)
@wp.func
def _warp_first_joint_speed(world: int, joint_vel: wp.array2d(dtype=float)):
    return joint_vel[world, 0]


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises CUDA graph replay on Newton")
@pytest.mark.parametrize("task", ["Velocity-Flat-Go2", "Tracking-Flat-G1"])
def test_warp_manager_lifecycle(task, monkeypatch):
    import locolab.tasks  # noqa: F401

    overrides = ["physics=newton_mjwarp"]
    if task == "Tracking-Flat-G1":
        clip = os.environ.get("LOCOLAB_TEST_MOTION")
        if not clip:
            pytest.skip("Set LOCOLAB_TEST_MOTION to a G1 motion clip")
        overrides.append(f"env.commands.motion.motion_file={clip}")
    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=overrides)
    cfg.scene.num_envs = 8
    cfg.compute_final_obs = True
    for group in vars(cfg.observations).values():
        if hasattr(group, "enable_corruption"):
            group.enable_corruption = False
    # The task ID is deliberately unknown to the backend.
    alias = "MDP2-Test-Manager-v0"
    monkeypatch.setitem(gym.registry, alias, gym.envs.registration.EnvSpec(id=alias, entry_point=ManagerBasedRLEnv))
    original_reset = ManagerTaskMDP2Env._reset_worlds

    def checked_reset(env, mask):
        if mask is env._resets:
            # A reward may depend on the outgoing command, a stateful history, or a world about to reset.
            for i, name in enumerate(env.reward_manager.active_terms):
                assert env.cfg.task.rewards[name].term.warp is not None
                term = env.reward_manager.get_term_cfg(name)
                expected = term.func(env, **term.params) * term.weight
                torch.testing.assert_close(env.reward_manager._step_reward[:, i], expected, atol=2e-4, rtol=4e-4)
            for i, name in enumerate(env.termination_manager.active_terms):
                term = env.termination_manager.get_term_cfg(name)
                assert (
                    isinstance(env.cfg.task.terminations[name], mdp2.TimeLimit)
                    or env.cfg.task.terminations[name].term.warp is not None
                )
                torch.testing.assert_close(env.termination_manager._term_dones[:, i], term.func(env, **term.params))
            for name in env.action_manager.active_terms:
                outer = env.action_manager.get_term(name)
                inner = getattr(outer, "_term", outer)
                offset = inner._motion.joint_pos if hasattr(inner, "_motion") else inner._offset
                expected = inner.raw_actions * inner._scale + offset
                if inner.cfg.clip is not None:
                    expected = expected.clamp(inner._clip[..., 0], inner._clip[..., 1])
                torch.testing.assert_close(inner.processed_actions, expected)
                if hasattr(outer, "delay_steps"):
                    expected = outer.action_history[torch.arange(env.num_envs, device=env.device), outer.delay_steps]
                if hasattr(inner, "_encoder_bias"):
                    expected = expected - inner._encoder_bias[:, inner._joint_ids]
                torch.testing.assert_close(inner._asset.data.joint_pos_target.torch[:, inner._joint_ids], expected)
        original_reset(env, mask)
        if mask is env._resets:
            reference.reset(mask.torch.nonzero().flatten())

    monkeypatch.setattr(ManagerTaskMDP2Env, "_reset_worlds", checked_reset)
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = make_mdp_env(alias, cfg, "warp")
        try:
            assert env._native_actions
            reference = ObservationManager(cfg.observations, env)
            obs, _ = env.reset(seed=42)
            torch.testing.assert_close(obs, reference.compute(update_history=True), atol=2e-5, rtol=2e-5)
            for role in ("actions", "commands", "observations", "rewards", "terminations", "events"):
                assert not env.torch_mdp_terms[role], (role, env.torch_mdp_terms[role])
            push_name = env.event_manager.active_terms["interval"][0]
            push = env.event_manager.get_term_cfg(push_name)
            robot = env.scene["robot"]
            ids = torch.tensor([0, 2], device=env.device)
            # Curricula mutate velocity_range. Only the selected worlds receive the new impulse.
            for speed in (0.25, -0.125):
                before = robot.data.root_com_vel_w.torch.clone()
                push.func(env, ids, **{**push.params, "velocity_range": {"x": (speed, speed)}})
                before[ids, 0] += speed
                torch.testing.assert_close(robot.data.root_com_vel_w.torch, before, rtol=1e-5, atol=1e-5)
            for step in range(8):
                if task == "Tracking-Flat-G1" and step == 6:
                    motion = env.command_manager.get_term("motion")
                    motion.time_steps[0] = motion.motion.frame_end[motion.time_steps[0]] - 1
                if step == 3:
                    env.episode_length_buf[::2] = env.max_episode_length - 1
                old_obs, snapshot = obs["policy"], obs["policy"].clone()
                obs, reward, terminated, truncated, extras = env.step(
                    torch.randn(env.action_space.shape, device=env.device)
                )
                torch.testing.assert_close(old_obs, snapshot)
                torch.testing.assert_close(obs, reference.compute(update_history=True), atol=2e-5, rtol=2e-5)
                torch.testing.assert_close(reward, env.reward_manager._step_reward.sum(1) * env.step_dt)
                if step == 3:
                    assert truncated[::2].all() and (~(terminated | truncated))[1::2].any()
                    assert (env.episode_length_buf[::2] == 0).all()
                    assert "policy" in extras["final_obs"]
                assert env.common_step_counter == step + 1
            assert env.is_captured
        finally:
            env.close()


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises MDP2 observation graphs on Newton")
def test_observation_noise_and_unknown_term():
    import locolab.tasks  # noqa: F401

    from isaaclab.envs import mdp

    cfg, _ = resolve_task_config("Velocity-Flat-Go2", "z_rl_cfg_entry_point", overrides=["physics=newton_mjwarp"])
    cfg.scene.num_envs = 8
    cfg.observations.policy.history_length = 0
    cfg.observations.policy.enable_corruption = True

    def base_lin_vel(env):
        # Same name as a native term, different semantics.
        return 2.0 * mdp.base_lin_vel(env)

    cfg.observations.critic.base_lin_vel.func = base_lin_vel
    cfg.rewards.first_joint_speed = RewardTermCfg(func=_first_joint_speed, weight=1.0)
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = make_mdp_env("Velocity-Flat-Go2", cfg, "warp")
        try:
            env.reset(seed=42)
            manager = env.observation_manager
            assert env.torch_mdp_terms["observations"] == ["critic.base_lin_vel"]
            assert env.torch_mdp_terms["observation_postprocessing"] == ["critic"]
            reference = ObservationManager(cfg.observations, env)
            torch.testing.assert_close(
                manager.compute_group("critic"), reference.compute_group("critic"), atol=2e-5, rtol=2e-5
            )
            manager.reseed(17)
            first = manager.compute_group("policy")
            second = manager.compute_group("policy")
            assert not torch.equal(first, second)
            manager.reseed(17)
            torch.testing.assert_close(manager.compute_group("policy"), first, atol=0, rtol=0)
            assert env.cfg.task.rewards["first_joint_speed"].term.warp.compute is _warp_first_joint_speed
            # The first term is angular velocity with additive uniform noise in [-0.2, 0.2].
            assert ((first[:, :3] - mdp.base_ang_vel(env)).abs() <= 0.20001).all()
            _, _, terminated, truncated, _ = env.step(torch.ones(env.action_space.shape, device=env.device))
            live = ~(terminated | truncated)
            assert live.any()
            index = env.reward_manager.active_terms.index("first_joint_speed")
            torch.testing.assert_close(env.reward_manager._step_reward[live, index], _first_joint_speed(env)[live])
        finally:
            env.close()
