"""Compare Warp terms with their manager references at the same point in a real Newton step."""

import os
from argparse import Namespace

import gymnasium as gym
import pytest
import torch
import warp as wp
from isaaclab_experimental import mdp2
from locolab.utils.mdp2.backend import apply_mdp_backend, make_mdp_env, wrap_z_rl_env
from locolab.utils.mdp2.conversion import warp_for
from locolab.utils.mdp2.envs.compat import CompatManagerMDP2Env

from isaaclab.app import launch_simulation
from isaaclab.managers import ObservationManager, ObservationTermCfg, RewardTermCfg

from isaaclab_tasks.utils.hydra import resolve_task_config


def _first_joint_speed(env):
    return env.scene["robot"].data.joint_vel.torch[:, 0]


@warp_for(_first_joint_speed)
@wp.func
def _warp_first_joint_speed(world: int, joint_vel: wp.array2d(dtype=float)):
    return joint_vel[world, 0]


def _speed_pair(env, gain):
    return env.scene["robot"].data.joint_vel.torch[:, :2] * gain


@warp_for(_speed_pair)
@wp.func
def _warp_speed_pair(world: int, column: int, joint_vel: wp.array2d(dtype=float), gain: float):
    return joint_vel[world, column] * gain


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises CUDA graph replay on Newton")
@pytest.mark.parametrize("task", ["Velocity-Flat-Go2", "Velocity-Flat-Go2W", "Velocity-Flat-G1", "Tracking-Flat-G1"])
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
    original_reset = CompatManagerMDP2Env._reset_worlds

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
                assert outer.action_names == inner.action_names
                offset = inner._motion.joint_pos if hasattr(inner, "_motion") else inner._offset
                expected = inner.raw_actions * inner._scale + offset
                if inner.cfg.clip is not None:
                    expected = expected.clamp(inner._clip[..., 0], inner._clip[..., 1])
                torch.testing.assert_close(inner.processed_actions, expected)
                if hasattr(outer, "delay_steps"):
                    expected = outer.action_history[torch.arange(env.num_envs, device=env.device), outer.delay_steps]
                if hasattr(inner, "_encoder_bias"):
                    expected = expected - inner._encoder_bias[:, inner._joint_ids]
                targets = inner._asset.actuators.target_command
                target = targets.velocity if name == "wheel_vel" else targets.position
                torch.testing.assert_close(target.torch[:, inner._joint_ids], expected)
        original_reset(env, mask)
        if mask is env._resets:
            reference.reset(mask.torch.nonzero().flatten())

    monkeypatch.setattr(CompatManagerMDP2Env, "_reset_worlds", checked_reset)
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = CompatManagerMDP2Env(cfg=cfg)
        try:
            assert env._native_actions
            if task == "Tracking-Flat-G1":
                history = env.scene["self_collision_contact_forces"].data.normal_force_matrix_w_history
                assert history.shape[2:4] == (18, 18)
            reference = ObservationManager(cfg.observations, env)
            if task == "Velocity-Flat-Go2":
                torch.testing.assert_close(
                    env.observation_manager.compute_group("policy"), reference.compute_group("policy")
                )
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
                torch.testing.assert_close(env.observation_manager.compute_group("policy"), obs["policy"])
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
    cfg.observations.critic.joint_vel = ObservationTermCfg(func=_speed_pair, params={"gain": 1.5})
    cfg.rewards.first_joint_speed = RewardTermCfg(func=_first_joint_speed, weight=1.0)
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = make_mdp_env("Velocity-Flat-Go2", cfg, "mdp2")
        try:
            env.reset(seed=42)
            manager = env.observation_manager
            assert env.torch_mdp_terms["observations"] == ["critic.base_lin_vel"]
            assert env.torch_mdp_terms["observation_postprocessing"] == ["critic"]
            assert manager.group_obs_term_layout["critic"]["joint_vel"].shape == (1, 2)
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
            columns = manager.group_obs_term_layout["critic"]["joint_vel"][-1]
            torch.testing.assert_close(env.obs_buf["critic"][:, columns], _speed_pair(env, 1.5))
            live = ~(terminated | truncated)
            assert live.any()
            index = env.reward_manager.active_terms.index("first_joint_speed")
            torch.testing.assert_close(env.reward_manager._step_reward[live, index], _first_joint_speed(env)[live])
        finally:
            env.close()


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Compares eager and captured Newton rollouts")
def test_manager_capture():
    import locolab.tasks  # noqa: F401
    from isaaclab_experimental.envs import MDP2RLEnvCfg
    from isaaclab_experimental.envs.mdp2_verify import verify_capture

    cfg, _ = resolve_task_config("Velocity-Flat-Go2", "z_rl_cfg_entry_point", overrides=["physics=newton_mjwarp"])
    cfg.scene.num_envs = 8
    cfg.observations.policy.history_order = "time"
    cfg.observations.policy.history_newest_first = True

    class CheckedEnv(CompatManagerMDP2Env):
        def __init__(self, run):
            task = cfg.copy()
            task.sim, task.scene, task.seed, task.capture = run.sim, run.scene, run.seed, run.capture
            super().__init__(task)

        def step(self, action):
            result = super().step(action)
            # Layout rows are chronological even when the policy receives newest-first frames.
            indices = self.observation_manager.group_obs_term_layout["policy"]["actions"]
            latest = result[0]["policy"][:, indices[-1]]
            torch.testing.assert_close(latest, self.action_manager.action)
            return result

    run = MDP2RLEnvCfg(sim=cfg.sim, scene=cfg.scene, seed=cfg.seed, decimation=cfg.decimation, task=mdp2.TaskCfg())
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        verify_capture(CheckedEnv, run, num_steps=8)


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises G1 schedules across graph replays")
def test_native_g1_velocity_schedule():
    import locolab.tasks  # noqa: F401

    task = "Velocity-Flat-G1"
    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=["physics=newton_steel"])
    cfg.scene.num_envs = 8
    cfg.episode_length_s = 0.08
    cfg.events.assistive_force.interval_range_s = (0.04, 0.04)
    cfg.events.assistive_force.params["decay_steps"] = 6
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = make_mdp_env(task, cfg, "mdp2")
        try:
            assert env.native_execution
            env.reset(seed=42)
            action = torch.zeros(env.action_space.shape, device=env.device)
            composer = env.scene["robot"].permanent_wrench_composer
            for step in range(1, 8):
                if step == 4:
                    # Only the outgoing episode should contribute to the curriculum decision.
                    env.episode_length_buf.zero_()
                    env.episode_length_buf[0] = env.max_episode_length - 1
                    env._episode_rewards.fill_(-100.0)
                    env._episode_rewards[:, 0] = 100.0
                *_, info = env.step(action)
                forces, _, _ = composer.get_forces_and_torques()
                total = wp.to_torch(forces).norm(dim=-1).sum(1)
                torch.testing.assert_close(total, torch.full_like(total, 300 - 100 * (step // 2)), atol=1e-4, rtol=1e-5)
                assert env.common_step_counter == step
                assert info["log"]["Curriculum/lin_vel_cmd_levels"].item() == pytest.approx(0.5 if step < 4 else 0.6)
            assert env.is_captured
            bounds = env.cfg.task.commands["base_velocity"].params["bounds"].numpy()
            assert bounds[0, :3, 1] == pytest.approx([0.6, 0.3, 0.6])
            limits = env.cfg.task.events["push_robot_by_setting_velocity"].params["limits"].numpy()
            assert limits[0, :2, 1] == pytest.approx([0.2, 0.2])
        finally:
            env.close()


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises MJWarp's captured velocity step")
@pytest.mark.parametrize("task", ["Velocity-Flat-Go2W", "Velocity-Flat-G1"])
def test_mjwarp_captured_step(task):
    import locolab.tasks  # noqa: F401
    import mujoco_warp as mjw

    if not hasattr(mjw.Data, "fuse_dense_newton"):
        pytest.skip("Requires LocoLab's private MJWarp patch")
    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=["physics=newton_mjwarp"])
    cfg.scene.num_envs = 2048
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = make_mdp_env(task, cfg, "mdp2")
        try:
            backend = env.sim.backend_manager.backend
            solver = backend.solver
            model, data = solver.mjw_model, solver.mjw_data
            env.reset(seed=42)
            action = torch.zeros(env.action_space.shape, device=env.device)
            for _ in range(16):
                env.step(action)
            assert env.is_captured and data.contact_stream is None
            if task == "Velocity-Flat-G1":
                # Dropping all contacts must clear every force from the previous replay.
                assert not data.fuse_dense_newton
                forces = backend.contact_observables.contact_f
                assert wp.to_torch(forces).any()
                backend.contacts.rigid_contact_count.zero_()
                solver._populate_contact_observables(backend.contacts, forces, preserve_geometry=True)
                assert solver._previous_force_count.numpy()[0] == 0
                assert not wp.to_torch(forces).any()
                return

            assert data.fuse_dense_newton
            assert data.nefc.numpy().max() > 32  # Exercise the second pass over constraint rows.

            # Replay the same assembled system and warm start with both solver paths.
            outputs = (data.qacc, data.qfrc_constraint, data.solver_niter, data.overflow)
            data.fuse_dense_newton = False
            data.overflow.zero_()
            mjw.solve(model, data)
            reference = [buf.numpy().copy() for buf in outputs]
            data.fuse_dense_newton = True
            data.overflow.zero_()
            mjw.solve(model, data)
            for buf, expected in zip(outputs, reference):
                torch.testing.assert_close(buf.numpy(), expected)
        finally:
            env.close()


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Compares Newton terrain scans across partial resets")
def test_go2w_control_step_scan():
    import locolab.tasks  # noqa: F401
    from isaaclab_experimental.envs import MDP2RLEnvCfg
    from isaaclab_experimental.envs.mdp2_verify import verify_capture

    cfg, _ = resolve_task_config("Velocity-Rough-Go2W", "z_rl_cfg_entry_point", overrides=["physics=newton_steel"])
    cfg.scene.num_envs = 8
    terrain = cfg.scene.terrain.terrain_generator
    terrain.num_rows, terrain.num_cols, terrain.seed = 3, 8, 42

    class CheckedEnv(CompatManagerMDP2Env):
        def __init__(self, run):
            task = cfg.copy()
            task.sim, task.seed, task.capture = run.sim, run.seed, run.capture
            task.scene = run.scene.replace(lazy_sensor_update=run.capture)
            super().__init__(task)

        def step_buffers(self):
            data = self.scene["height_scanner"].data
            return {
                **super().step_buffers(),
                "hits": data.ray_hits_w.torch,
                "normals": data.ray_normals_w.torch,
                "distances": data.ray_distances.torch,
                "reward_terms": self.transition.reward_terms.torch,
            }

        def step(self, action):
            scanner = self.scene["height_scanner"]
            before = scanner._capture_count
            result = super().step(action)
            scans = 1 if self.cfg.capture else self.cfg.decimation
            assert scanner._capture_count - before == scans + int(self.reset_buf.any())
            return result

    run = MDP2RLEnvCfg(sim=cfg.sim, scene=cfg.scene, seed=cfg.seed, decimation=cfg.decimation, task=mdp2.TaskCfg())
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        verify_capture(CheckedEnv, run, num_steps=8)


def test_split_play_registration():
    import locolab.tasks  # noqa: F401
    from locolab.utils.mdp2.z_rl.split_runner import SplitRunner

    from isaaclab.utils.string import string_to_callable

    task = "Velocity-Flat-Go2-WalkStand"
    train, agent = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=[])
    play, playback = resolve_task_config(f"{task}-Play", "z_rl_cfg_entry_point", play_mode=True, overrides=[])
    assert gym.spec(task).kwargs["mdp2_env_entry_point"].endswith(":MDP2SplitEnv")
    assert gym.spec(f"{task}-Play").kwargs["mdp2_env_entry_point"].endswith(":MDP2RLEnv")
    assert agent.experiment_name == playback.experiment_name
    assert string_to_callable(agent.class_name) is SplitRunner
    assert list(play.task.subtasks) == list(train.task.subtasks) == ["walk", "stand"]
    assert all(group.events["push_robot"] is None for group in play.task.subtasks.values())
    with pytest.raises(ValueError, match="--mdp_backend mdp2"):
        apply_mdp_backend(train, "torch")


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Runs independent Newton simulations on CUDA")
def test_split_shared_policy_and_independent_steps():
    import locolab.tasks  # noqa: F401
    from isaaclab_experimental.envs import MDP2SplitEnv

    task = "Velocity-Flat-Go2-WalkStand"
    cfg, _ = resolve_task_config(
        task, "z_rl_cfg_entry_point", overrides=["env.scene.num_envs=8", 'env.task.worlds={"walk":6,"stand":2}']
    )
    cfg.seed = 42
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = make_mdp_env(task, apply_mdp_backend(cfg, "mdp2"), "mdp2")
        try:
            assert isinstance(env, MDP2SplitEnv)
            assert env.rows == {"walk": slice(0, 6), "stand": slice(6, 8)}
            policy = wrap_z_rl_env(env, clip_actions=1.0)
            original = policy.get_observations()["policy"]
            saved = original.clone()
            ages = torch.arange(8, device=env.device, dtype=torch.int32)
            policy.episode_length_buf = ages
            torch.testing.assert_close(policy.episode_length_buf, ages)
            action = torch.full(env.action_space.shape, 2.0, device=env.device)
            for _ in range(3):
                obs, reward, done, info = policy.step(action)
                assert info["stepped"].all()
                assert obs["policy"].shape == (8, 48)
                assert torch.isfinite(reward).all() and done.shape == (8,)
            torch.testing.assert_close(original, saved)
            assert not torch.equal(original, obs["policy"])
            assert all(group.is_captured for group in env.groups.values())
            assert all((group.actions.torch.abs() <= 1.0).all() for group in env.groups.values())
            stand = env.groups["stand"]
            held = stand.scene["robot"].data.joint_pos.torch.clone()
            for _ in range(2):
                _, _, _, _, info = env.step(action, groups=["walk"])
                assert info["stepped"].tolist() == [True] * 6 + [False] * 2
            torch.testing.assert_close(stand.scene["robot"].data.joint_pos.torch, held)
            assert env.groups["walk"].common_step_counter == 5
            assert stand.common_step_counter == 3
            logs = policy.make_command_metric_compute_function()()
            for name in env.groups:
                assert any(key.startswith(f"{name}/") for key in logs)
        finally:
            env.close()


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Runs three Newton simulations with distinct control rates")
@pytest.mark.parametrize("patr", [False, True])
def test_mixed_groups_control_intervals(patr):
    from unittest.mock import Mock

    from locolab.entrypoints.z_rl.train import _configure_curriculum_checkpoint
    from locolab.tasks.manager_based.locomotion.velocity.config.unitree_go2.mixed_env_cfg import Go2MixedEnvCfg
    from locolab.tasks.manager_based.locomotion.velocity.mdp2.patr import add_patr
    from locolab.utils.mdp2.envs.split_cfg import create_split_env
    from locolab.utils.mdp2.z_rl.split_runner import group_schedule

    from isaaclab_tasks.utils.hydra import resolve_presets

    cfg = resolve_presets(Go2MixedEnvCfg())
    cfg.scene.num_envs = 12
    cfg.group_decimation = {"turn": 8, "stand": 16}
    cfg.seed = 42
    if patr:
        walk = cfg.task.subtasks["walk"]
        add_patr(walk, cfg.scene.terrain.terrain_generator, walk.terminations["time_out"].episode_length_s)
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = create_split_env(cfg)
        try:
            policy = wrap_z_rl_env(env, clip_actions=1.0)
            runner = Mock()
            save = runner.save
            _configure_curriculum_checkpoint(runner, env, resume=False, mdp_backend="mdp2")
            if not patr:
                assert runner.save is save
            assert [group.step_dt for group in env.groups.values()] == pytest.approx([0.02, 0.04, 0.08])
            assert cfg.decimation == 4
            actions = torch.zeros(env.action_space.shape, device=env.device)
            walk = env.groups["walk"]
            if patr:
                walk.scene.env_origins[0, 0] -= 5.0
                walk.episode_length_buf[0] = walk.max_episode_length - 1
            for active in group_schedule(env.groups, None, 8):
                obs, reward, _, info = policy.step(actions, groups=active)
                assert obs["policy"].shape == (12, 48)
                assert torch.isfinite(reward).all()
                for name, row in env.rows.items():
                    assert info["stepped"][row].tolist() == [name in active] * 4
            for group in env.groups.values():
                assert group.is_captured
                assert group.common_step_counter * group.step_dt == pytest.approx(0.16)
                assert group.max_episode_length * group.step_dt == pytest.approx(20.0)
                assert group.scene.terrain.terrain_types.unique().numel() == 2
            if patr:
                assert walk._step_graph is not None
                assert mdp2.quantities.commanded_distance not in env.groups["turn"].state.arrays
                runner.save("model.pt")
                before = save.call_args.kwargs["infos"]["mdp2_curriculum"]["walk"]
                assert before["events.terrain_levels.level"].tolist() == [1, 0, 0, 0]
                policy.step(actions, groups=["turn"])
                torch.testing.assert_close(walk.checkpoint(), before)
                logs = policy.make_command_metric_compute_function()()
                assert logs["walk/Curriculum/terrain_levels/all"] == 0.25
                assert "turn/Curriculum/terrain_levels/all" not in logs
        finally:
            env.close()


@pytest.mark.skipif(
    not torch.cuda.is_available(), reason="Compares the compiled manager task with native eager execution"
)
@pytest.mark.parametrize(
    "task_name, patr",
    [
        ("Velocity-Flat-Go2", False),
        ("Velocity-Rough-Go2", False),
        ("Velocity-Rough-Go2", True),
        ("Velocity-Flat-Go2W", False),
        ("Velocity-Rough-Go2W", False),
    ],
)
def test_native_velocity_from_manager(task_name, patr):
    import locolab.tasks  # noqa: F401
    from isaaclab_experimental.envs import MDP2RLEnvCfg
    from isaaclab_experimental.envs.mdp2_verify import verify_capture
    from locolab.utils.mdp2.envs.native import NativeManagerMDP2Env

    cfg, _ = resolve_task_config(task_name, "z_rl_cfg_entry_point", overrides=["env.scene.num_envs=8"])
    rough = "Rough" in task_name
    wheels = task_name.endswith("Go2W")
    if rough:
        terrain = cfg.scene.terrain.terrain_generator
        terrain.num_rows, terrain.num_cols, terrain.seed = 3, 8 if wheels else 4, 42
        if patr:
            from locolab.tasks.manager_based.locomotion.velocity.mdp import terrain_levels_patr

            cfg.curriculum.terrain_levels.func = terrain_levels_patr
            cfg.curriculum.terrain_levels.params.update(min_episodes=1.0, s_cut=0.25, d_up=0.2)
    cfg.commands.base_velocity.resampling_time_range = (0.04, 0.04)
    cfg.events.push_robot_by_setting_velocity.interval_range_s = (0.06, 0.06)
    cfg.observations.policy.enable_corruption = False
    cfg.compute_final_obs = True

    class CheckedEnv(NativeManagerMDP2Env):
        def __init__(self, run):
            task = cfg.copy()
            task.sim, task.scene, task.seed, task.capture = run.sim, run.scene, run.seed, run.capture
            if rough:
                # Compare the original per-substep schedule with lazy scans in the captured rollout.
                task.scene = run.scene.replace(lazy_sensor_update=run.capture)
            super().__init__(task)
            self.reference = ObservationManager(task.observations, self)
            assert self.cfg.task.events["push_robot_by_setting_velocity"].mode is mdp2.EventMode.INTERVAL
            assert self.cfg.task.commands["base_velocity"].resampling_time_range == (0.04, 0.04)

        def reset(self, *args, **kwargs):
            obs, info = super().reset(*args, **kwargs)
            self.reference.reset()
            torch.testing.assert_close(obs, self.reference.compute(update_history=True), atol=2e-5, rtol=2e-5)
            return obs, info

        def step_buffers(self):
            buffers = super().step_buffers()
            if rough:
                scanner = self.scene["height_scanner"]
                buffers["hits"] = scanner.data.ray_hits_w.torch
                buffers["distances"] = scanner.data.ray_distances.torch
                buffers["normals"] = scanner.data.ray_normals_w.torch
                buffers["scan_time"] = wp.to_torch(scanner._timestamp_last_update)
                buffers["contacts"] = self.scene["contact_forces"].data.net_forces_w_history.torch
                buffers["reward_terms"] = self.transition.reward_terms.torch
                buffers["final_critic"] = self.extras["final_obs"]["critic"]
            return buffers

        def step(self, action):
            previous = self.obs_buf["policy"]
            saved = previous.clone()
            if rough:
                scanner = self.scene["height_scanner"]
                before = scanner._capture_count
            result = super().step(action)
            if rough and self.common_step_counter == 1:
                # This warmup step runs in Python before the graph is captured.
                assert scanner._capture_count - before == (2 if self.cfg.capture else self.cfg.decimation + 1)
                if self.cfg.capture:
                    assert scanner._ground_mesh is not None
            obs, _, terminated, truncated, extras = result
            ids = (terminated | truncated).nonzero().flatten()
            self.reference.reset(ids)
            torch.testing.assert_close(previous, saved)
            torch.testing.assert_close(obs, self.reference.compute(update_history=True), atol=2e-5, rtol=2e-5)
            torch.testing.assert_close(self.observation_manager.compute(), obs)
            assert extras["final_obs"]["policy"].shape == (8, 265 if wheels else 225)
            assert obs["critic"].shape == (8, (84 if wheels else 76) + (187 if rough else 0))
            term = self.action_manager.get_term("joint_pos")
            if wheels:
                wheel = self.action_manager.get_term("wheel_vel")
                torch.testing.assert_close(term.delay_steps, wheel.delay_steps)
                active = ~(terminated | truncated)
                torch.testing.assert_close(term.raw_actions[active], action[active, :12])
                torch.testing.assert_close(wheel.raw_actions[active], action[active, 12:])
                targets = self.scene["robot"].actuators.target_command.velocity.torch
                torch.testing.assert_close(targets[active][:, wheel._joint_ids], action[active, 12:] * 8.0)
                assert not wheel.raw_actions[ids].any()
                torch.testing.assert_close(
                    wheel.action_history[ids], wheel.processed_actions[ids, None].expand_as(wheel.action_history[ids])
                )
            cmd = self.command_manager.get_term("base_velocity")
            assert (cmd.time_left > 0).all()
            if ids.numel():
                assert (cmd.command_counter[ids] == 1).all()
                assert not self.action_manager.prev_action[ids].any()
                assert not term.raw_actions[ids].any()
                torch.testing.assert_close(
                    term.action_history[ids], term.processed_actions[ids, None].expand_as(term.action_history[ids])
                )
            if self.cfg.capture and self.common_step_counter >= 2:
                assert self._step_graph is not None and self.num_graphs == 1
            return result

    run = MDP2RLEnvCfg(sim=cfg.sim, scene=cfg.scene, seed=cfg.seed, decimation=cfg.decimation, task=mdp2.TaskCfg())
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        verify_capture(CheckedEnv, run, num_steps=8)


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Compares native tracking with and without graph capture")
def test_native_motion_capture():
    import locolab.tasks  # noqa: F401
    from isaaclab_experimental.envs import MDP2RLEnvCfg
    from isaaclab_experimental.envs.mdp2_verify import verify_capture
    from locolab.tasks.manager_based.locomotion.tracking.mdp.commands import MotionCommand
    from locolab.utils.mdp2.envs.native import NativeManagerMDP2Env

    clip = os.environ.get("LOCOLAB_TEST_MOTION")
    if not clip:
        pytest.skip("Set LOCOLAB_TEST_MOTION to a G1 motion clip")
    cfg, _ = resolve_task_config("Tracking-Flat-G1", "z_rl_cfg_entry_point", overrides=["env.scene.num_envs=8"])
    cfg.commands.motion.motion_file = clip
    cfg.commands.motion.command_frame_offsets = (-2, 0, 3)
    cfg.commands.motion.adaptive_kernel_size = 3
    cfg.observations.policy.enable_corruption = False
    cfg.observations.policy.history_length = 3
    cfg.compute_final_obs = True

    class CheckedEnv(NativeManagerMDP2Env):
        def __init__(self, run):
            task = cfg.copy()
            task.sim, task.scene, task.seed, task.capture = run.sim, run.scene, run.seed, run.capture
            super().__init__(task)
            self.reference = ObservationManager(task.observations, self)

        def reset(self):
            obs, info = super().reset()
            self.reference.reset()
            torch.testing.assert_close(obs, self.reference.compute(update_history=True), atol=2e-5, rtol=2e-5)
            return obs, info

        def step(self, action):
            cmd = self.command_manager.get_term("motion")
            if self.common_step_counter == 2:
                # A true failure and staggered timeouts must not both feed the failure histogram.
                cmd.body_pos_relative_w[0, :, 2] += 2.0
            outgoing = cmd.time_steps.clone()
            before = cmd.bin_failed_count.clone()
            result = super().step(action)
            obs, _, terminated, truncated, extras = result
            if self.common_step_counter == 3:
                assert terminated[0] and truncated.any()
            failed = torch.bincount(cmd.frame_bin[outgoing[terminated]], minlength=cmd.bin_count)
            alpha = cmd.cfg.adaptive_alpha
            torch.testing.assert_close(cmd.bin_failed_count, (1 - alpha) * before + alpha * failed)
            done = terminated | truncated
            self.reference.reset(done.nonzero().flatten())
            torch.testing.assert_close(obs, self.reference.compute(update_history=True), atol=2e-5, rtol=2e-5)
            torch.testing.assert_close(self.state.arrays[mdp2.commands.motion].torch, MotionCommand.command.fget(cmd))
            assert extras["final_obs"]["policy"].shape == obs["policy"].shape == (8, 801)
            assert not self.action_manager.get_term("joint_pos").raw_actions[done].any()
            if self.cfg.capture and self.common_step_counter >= 2:
                assert self._step_graph is not None and self.num_graphs == 1
            return result

    run = MDP2RLEnvCfg(sim=cfg.sim, scene=cfg.scene, seed=cfg.seed, decimation=cfg.decimation, task=mdp2.TaskCfg())
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        verify_capture(CheckedEnv, run, num_steps=8)


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises clip changes during CUDA graph replay")
def test_native_motion_wrap(tmp_path):
    import locolab.tasks  # noqa: F401

    clip = os.environ.get("LOCOLAB_TEST_MOTION")
    if not clip:
        pytest.skip("Set LOCOLAB_TEST_MOTION to a G1 motion clip")
    for name in ("a.npz", "b.npz"):
        (tmp_path / name).symlink_to(os.path.abspath(clip))
    task = "Tracking-Flat-G1"
    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=["env.scene.num_envs=4"])
    motion = cfg.commands.motion
    motion.motion_file = str(tmp_path)
    motion.sampling_mode = "start"
    motion.pose_range = {}
    motion.velocity_range = {}
    motion.joint_position_range = (0.0, 0.0)
    cfg.terminations.anchor_pos = cfg.terminations.anchor_ori = cfg.terminations.ee_body_pos = None
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = make_mdp_env(task, apply_mdp_backend(cfg, "mdp2"), "mdp2")
        try:
            obs, _ = env.reset()
            assert obs["policy"].shape == (4, 151) and obs["critic"].shape == (4, 289)
            cmd = env.command_manager.get_term("motion")
            second = int(cmd.motion.clip_starts[1])
            assert cmd.time_steps.tolist() == [0, second, 0, second]
            actions = torch.full(env.action_space.shape, 0.1, device=env.device)
            env.step(actions)
            cmd.time_steps[0] = second - 1
            env.episode_length_buf[1] = env.max_episode_length - 1
            cmd.time_left[2] = 0
            # Same step, four cases: wrap, episode reset, timer resample, normal advance.
            _, _, terminated, truncated, _ = env.step(actions)
            assert env._step_graph is not None and not terminated.any()
            assert truncated.tolist() == [False, True, False, False]
            assert env.episode_length_buf.tolist() == [2, 0, 2, 2]
            assert cmd.command_counter.tolist() == [1, 1, 2, 1]
            assert cmd.time_steps.tolist() == [second, 1, second + 1, second + 2]
            torch.testing.assert_close(env.action_manager.action[0], actions[0])
            assert not env.action_manager.action[1].any()
            # A timed or episode reset places the robot at the drawn frame, then advances its reference.
            ids = torch.tensor([second, 0, second], device=env.device)
            expected = cmd.motion.root_pos[ids] + env.scene.env_origins[:3]
            torch.testing.assert_close(cmd.robot.data.root_link_pose_w.torch[:3, :3], expected)
            torch.testing.assert_close(cmd.robot_joint_vel[:3], cmd.motion.joint_vel[ids])
        finally:
            env.close()


def _terrain_commands(interval):
    from locolab.tasks.manager_based.locomotion.velocity.mdp import UniformVelocityCommandByTerrainCfg

    return UniformVelocityCommandByTerrainCfg(
        asset_name="robot",
        resampling_time_range=(interval, interval),
        rel_only_lin_vel_x_envs=0.0,
        heading_command=True,
        ranges=UniformVelocityCommandByTerrainCfg.Ranges(
            lin_vel_x=(0.5, 0.5), lin_vel_y=(0.0, 0.0), ang_vel_z=(-0.2, -0.2), heading=(1.0, 1.0)
        ),
        terrain_groups={
            "stairs": {"terrain_names": ["stairs_30"], "ranges": {"lin_vel_x": (1.0, 1.0), "ang_vel_z": (0.3, 0.3)}}
        },
    )


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises masked terrain resets inside a Newton graph")
def test_native_rough_curriculum():
    import locolab.tasks  # noqa: F401

    from isaaclab.envs.mdp import modify_reward_weight
    from isaaclab.managers import CurriculumTermCfg

    task = "Velocity-Rough-Go2"
    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=["env.scene.num_envs=8"])
    generator = cfg.scene.terrain.terrain_generator
    generator.num_rows, generator.num_cols, generator.seed = 3, 4, 42
    cfg.commands.base_velocity = _terrain_commands(0.02)
    cfg.curriculum.tracking = CurriculumTermCfg(
        func=modify_reward_weight, params={"term_name": "track_lin_vel_xy_exp", "weight": 0.0, "num_steps": 1}
    )
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = make_mdp_env(task, apply_mdp_backend(cfg, "mdp2"), "mdp2")
        try:
            terrain = env.scene.terrain
            saved = env.checkpoint()
            saved["events.terrain_levels.level"].fill_(1)
            env.restore(saved)
            env.reset()
            assert (terrain.terrain_levels == 1).all()
            actions = torch.zeros(env.action_space.shape, device=env.device)
            env.step(actions)
            env.step(actions)
            graph = env._step_graph
            assert graph is not None
            # Force promotion, standing and demotion at the same time as command resampling.
            env.scene.env_origins[0, 0] -= 5.0
            cmd = env.command_manager.get_command("base_velocity")
            cmd[1] = 0.0
            env.episode_length_buf[:3] = env.max_episode_length - 1
            env.tune("rewards.track_ang_vel_z_exp.weight", 0.0, worlds=[0, 3])
            _, _, _, truncated, extras = env.step(actions)
            assert truncated.tolist() == [True] * 3 + [False] * 5
            assert terrain.terrain_levels.tolist() == [2, 1, 0, 1, 1, 1, 1, 1]
            expected = terrain.terrain_origins[terrain.terrain_levels, terrain.terrain_types]
            torch.testing.assert_close(env.scene.env_origins, expected)
            pos = env.scene["robot"].data.root_pos_w.torch
            assert (pos[:3, :2] - expected[:3, :2]).abs().max() <= 0.5
            torch.testing.assert_close(env.scene["height_scanner"].data.pos_w.torch[:, :2], pos[:, :2])
            stairs = terrain.env_terrain_indices == list(generator.sub_terrains).index("stairs_30")
            assert stairs.any() and not stairs.all()
            torch.testing.assert_close(cmd[:, 0], torch.where(stairs, 1.0, 0.5))
            torch.testing.assert_close(cmd[:, 2], torch.where(stairs, 0.3, -0.2))
            log = extras["log"]
            levels = terrain.terrain_levels.float()
            torch.testing.assert_close(log["Curriculum/terrain_levels/all"], levels.mean())
            torch.testing.assert_close(log["Curriculum/terrain_levels/stairs_30"], levels[stairs].mean())
            means = env.read_logs()
            torch.testing.assert_close(means["Curriculum/terrain_levels/stairs_30"], (2 + levels[stairs].mean()) / 3)

            env.step(actions)
            terms = env.transition.reward_terms.torch
            linear = terms[:, env._reward_names.index("track_lin_vel_xy_exp")]
            angular = terms[:, env._reward_names.index("track_ang_vel_z_exp")]
            assert (linear[:3] == 0.0).all() and (linear[3:] > 0.0).all()
            assert angular[0] == 0 and angular[3] > 0
            env.tune("rewards.track_ang_vel_z_exp.weight", 0.0, worlds=[3], at="step")
            env.step(actions)
            assert angular[3] == 0
            env.episode_length_buf.fill_(env.max_episode_length - 1)
            assert env.step(actions)[3].all()
            pos = env.scene["robot"].data.root_pos_w.torch
            torch.testing.assert_close(env.scene["height_scanner"].data.pos_w.torch[:, :2], pos[:, :2])
            assert env._step_graph is graph
        finally:
            env.close()


@pytest.mark.skipif(not torch.cuda.is_available(), reason="Exercises captured PATR reset events")
def test_native_patr_reassign_and_resume():
    import locolab.tasks  # noqa: F401
    from locolab.tasks.manager_based.locomotion.velocity.mdp import terrain_levels_patr

    task = "Velocity-Rough-Go2"
    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=["env.scene.num_envs=8"])
    cfg.curriculum.terrain_levels.func = terrain_levels_patr
    generator = cfg.scene.terrain.terrain_generator
    generator.num_rows, generator.num_cols, generator.seed = 2, 2, 42
    generator.sub_terrains = {k: generator.sub_terrains[k] for k in ("stairs_30", "stairs_30_inv")}
    cfg.curriculum.terrain_levels.params.update(alpha=0.0, min_episodes=1.0, s_cut=0.5, stats_decay=1.0)
    cfg.commands.base_velocity = _terrain_commands(2.0)
    with launch_simulation(cfg, Namespace()), torch.inference_mode():
        env = make_mdp_env(task, apply_mdp_backend(cfg, "mdp2"), "mdp2")
        try:
            terrain = env.scene.terrain
            command_cfg = cfg.commands.base_velocity
            reference = command_cfg.class_type(command_cfg, env)
            env.reset()
            actions = torch.zeros(env.action_space.shape, device=env.device)
            env.step(actions)
            # The first type solves one of two levels. Only the two finished donors switch to the other type.
            env.scene.env_origins[:2, 0] -= 5.0
            env.episode_length_buf[[0, 1, 4]] = env.max_episode_length - 1
            *_, extras = env.step(actions)
            graph = env._step_graph
            assert graph is not None
            log = extras["log"]
            assert log["Curriculum/terrain_levels/reallocated_fraction"] == 0.25
            assert log["Curriculum/terrain_levels/success_rate/stairs_30"] == 0.5
            assert log["Curriculum/terrain_levels/home/stairs_30"] == 0.5
            assert terrain.terrain_types.tolist() == [1, 1, 0, 0, 1, 1, 1, 1]
            cmd = env.command_manager.get_command("base_velocity")
            torch.testing.assert_close(cmd[:2], cmd[4:6])
            reference._resample_command(slice(None))
            reference._update_command()
            torch.testing.assert_close(cmd, reference.command)
            assert not terrain.terrain_levels.any()
            saved = env.checkpoint()
            assert saved["events.terrain_levels.totals"][:, :, 0].sum() == 3

            # The other donors fail. World 0 returns from a failed guest episode with its own level intact.
            env.episode_length_buf[[0, 2, 3]] = env.max_episode_length - 1
            env.step(actions)
            assert terrain.terrain_levels.tolist() == [1, 0, 0, 0, 0, 0, 0, 0]
            assert terrain.env_terrain_indices.tolist() == [0, 1, 0, 0, 1, 1, 1, 1]
            torch.testing.assert_close(cmd[0], cmd[2])
            torch.testing.assert_close(
                env.scene.env_origins, terrain.terrain_origins[terrain.terrain_levels, terrain.terrain_types]
            )
            env.restore(saved)
            env.reset()
            torch.testing.assert_close(env.checkpoint(), saved)
            assert env.read_logs()["Curriculum/terrain_levels/reallocated_fraction"] == 0.125
            assert env.read_logs()["Curriculum/terrain_levels/reallocated_fraction"] == 0.25
            assert terrain.terrain_types.tolist() == [1, 1, 0, 0, 1, 1, 1, 1]
            torch.testing.assert_close(cmd[:2], cmd[4:6])
            assert env._step_graph is graph
        finally:
            env.close()
