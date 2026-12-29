"""Check runtime selection and CLI overrides without creating a simulation."""

import argparse
from types import SimpleNamespace
from unittest.mock import Mock

import gymnasium as gym
import pytest
from locolab.entrypoints.common.cli import add_play_args, add_train_args
from locolab.entrypoints.rsl_rl.cli_args import add_rsl_rl_args, update_rsl_rl_cfg
from locolab.entrypoints.z_rl.cli_args import add_z_rl_args, update_z_rl_cfg
from locolab.utils.mdp2.backend import UnsupportedNativeTerm, apply_mdp_backend, make_mdp_env
from locolab.utils.mdp2.envs import base, compat, native

from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.managers import ObservationTermCfg, RewardTermCfg

from isaaclab_tasks.utils.hydra import resolve_task_config


@pytest.mark.parametrize(
    "library, add_args, update",
    [("z_rl", add_z_rl_args, update_z_rl_cfg), ("rsl_rl", add_rsl_rl_args, update_rsl_rl_cfg)],
)
def test_shared_cli(library, add_args, update):
    default = f"{library}_cfg_entry_point"
    parser = argparse.ArgumentParser()
    add_train_args(parser, agent_default=default)
    add_args(parser)
    assert parser.parse_args([]).mdp_backend == "torch"
    args = parser.parse_args(["--mdp_backend", "mdp2", "--agent", "custom", "--run_timestamp", "shared"])
    assert args.agent == f"{library}_custom_cfg_entry_point"
    assert args.run_timestamp == "shared"
    assert not hasattr(args, "frontend")
    agent = SimpleNamespace(resume=True, logger="tensorboard")
    assert update(agent, args).resume
    args = parser.parse_args(["--resume", "--load_run", "saved", "--seed", "-1"])
    agent.resume = False
    update(agent, args)
    assert agent.resume and agent.load_run == "saved" and 0 <= agent.seed <= 10000

    parser = argparse.ArgumentParser()
    add_play_args(parser, agent_default=default)
    for option in ("--real-time", "--realtime"):
        args = parser.parse_args([option, "--agent", default, "--mdp_backend", "mdp2", "--train_env_cfg", "--evaluate"])
        assert args.realtime and args.agent == default and args.mdp_backend == "mdp2"
        assert args.train_env_cfg and args.evaluate
    for backend in ("warp", "mdp2_compat"):
        with pytest.raises(SystemExit):
            parser.parse_args(["--mdp_backend", backend])


@pytest.fixture
def manager_task(monkeypatch):
    name = "MDP2-Auto-Test-v0"
    spec = gym.envs.registration.EnvSpec(id=name, entry_point=ManagerBasedRLEnv)
    monkeypatch.setitem(gym.registry, name, spec)
    return name


def test_native_selection_and_errors(manager_task, monkeypatch, capsys):
    manager, compiled = Mock(), Mock()
    monkeypatch.setattr(compat, "CompatManagerMDP2Env", manager)
    monkeypatch.setattr(native, "NativeManagerMDP2Env", compiled)
    cfg = SimpleNamespace()
    assert make_mdp_env(manager_task, cfg, "mdp2") is compiled.return_value
    message = capsys.readouterr().out
    assert f"{manager_task} | Isaac Lab MDP2RLEnv | native" in message
    assert "LocoLab" in message and "mdp2.TaskCfg" in message and "full control step" in message
    compiled.side_effect = ValueError("invalid event")
    with pytest.raises(ValueError, match="invalid event"):
        make_mdp_env(manager_task, cfg, "mdp2")
    manager.assert_not_called()


@pytest.mark.parametrize(
    "setting",
    [
        "env.rewards.custom_reward",
        "env.observations.policy.custom_observation",
        "env.commands.speed.debug_vis=True",
        "env.commands.speed.compute_command_metrics_every_step=True",
    ],
)
def test_fallback_before_scene_creation(manager_task, monkeypatch, capsys, setting):
    manager = Mock()
    monkeypatch.setattr(compat, "CompatManagerMDP2Env", manager)
    cfg = SimpleNamespace(commands={}, rewards={}, observations={})
    if setting == "env.rewards.custom_reward":
        cfg.rewards["custom_reward"] = RewardTermCfg(func=lambda env: env.reward_buf, weight=1.0)
    elif setting == "env.observations.policy.custom_observation":
        cfg.observations["policy"] = {"custom_observation": ObservationTermCfg(func=lambda env: env.actions.torch)}
    elif setting == "env.commands.speed.debug_vis=True":
        cfg.commands["speed"] = SimpleNamespace(debug_vis=True)
    else:
        cfg.commands["speed"] = SimpleNamespace(compute_command_metrics_every_step=True)
    assert make_mdp_env(manager_task, cfg, "mdp2") is manager.return_value
    message = capsys.readouterr().out
    assert f"{manager_task} | Isaac Lab MDP2RLEnv | fallback to LocoLab mdp2_compat" in message
    assert setting in message and "MDP2 runs physics" in message and "Managers handle" in message
    manager.assert_called_once_with(cfg=cfg)


@pytest.mark.parametrize(
    "task",
    [
        "Velocity-Flat-AS2",
        "Velocity-Flat-B2",
        "Velocity-Flat-G1",
        "Velocity-Flat-Go2",
        "Velocity-Rough-Go2",
        "Velocity-Flat-Go2W",
        "Velocity-Rough-Go2W",
        "Tracking-Flat-G1",
    ],
)
def test_default_tasks_pass_native_preflight(task, monkeypatch):
    import locolab.tasks  # noqa: F401

    def init_without_scene(self, cfg):
        self.sim = Mock()
        self.sim.backend_manager.backend.device.is_cuda = False

    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=[])
    monkeypatch.setattr(base.ManagerMDP2Env, "__init__", init_without_scene)
    result = make_mdp_env(task, apply_mdp_backend(cfg, "mdp2"), "mdp2")
    assert isinstance(result, native.NativeManagerMDP2Env)


def test_go2w_mjwarp_constraint_capacity():
    import locolab.tasks  # noqa: F401

    overrides = ["physics=newton_mjwarp"]
    flat, _ = resolve_task_config("Velocity-Flat-Go2W", "z_rl_cfg_entry_point", overrides=overrides)
    rough, _ = resolve_task_config("Velocity-Rough-Go2W", "z_rl_cfg_entry_point", overrides=overrides)
    assert flat.sim.physics.solver_cfg.njmax == 160
    assert rough.sim.physics.solver_cfg.njmax == 256


def test_go2_flat_steel_bvh_default_and_override():
    import locolab.tasks  # noqa: F401

    overrides = ["physics=newton_steel"]
    flat, _ = resolve_task_config("Velocity-Flat-Go2", "z_rl_cfg_entry_point", overrides=overrides)
    assert flat.sim.physics.bvh_constructor_geometry == "sah"
    overrides.append("env.sim.physics.bvh_constructor_geometry=cubql")
    custom, _ = resolve_task_config("Velocity-Flat-Go2", "z_rl_cfg_entry_point", overrides=overrides)
    assert custom.sim.physics.bvh_constructor_geometry == "cubql"


@pytest.mark.parametrize(
    "task",
    [
        "Velocity-Flat-AS2",
        "Velocity-Flat-B2",
        "Velocity-Flat-G1",
        "Velocity-Flat-Go2",
        "Velocity-Rough-Go2",
        "Velocity-Rough-Go2W",
    ],
)
def test_steel_contact_capacity_uses_runtime_world_count(task, monkeypatch):
    import locolab.tasks  # noqa: F401

    from isaaclab_newton.physics import NewtonCollisionPipelineCfg

    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=["physics=newton_steel"])
    cfg.scene.num_envs = 128
    monkeypatch.setattr(native, "NativeManagerMDP2Env", Mock())
    make_mdp_env(task, cfg, "mdp2")
    physics = cfg.sim.physics
    assert physics.collision_cfg.rigid_contact_max == 128 * physics.solver_cfg.articulation_constraint_max

    custom = NewtonCollisionPipelineCfg(rigid_contact_max=65536)
    physics.collision_cfg = custom
    make_mdp_env(task, cfg, "mdp2")
    assert physics.collision_cfg is custom

    physics.collision_cfg = None
    physics.solver_cfg.contact_gap_gate = 0.01
    make_mdp_env(task, cfg, "mdp2")
    assert physics.collision_cfg is None


@pytest.mark.parametrize("task", ["Velocity-Flat-Go2", "Velocity-Flat-Go2W"])
@pytest.mark.parametrize("robots, width, expected", [(4096, 256, 32), (8192, 256, 256), (4096, 64, 64)])
def test_velocity_steel_block_size(task, robots, width, expected, monkeypatch):
    import locolab.tasks  # noqa: F401

    cfg, _ = resolve_task_config(task, "z_rl_cfg_entry_point", overrides=["physics=newton_steel"])
    env = Mock()
    backend = env.sim.backend_manager.backend
    backend.device.is_cuda, backend.device.sm_count = True, 128
    backend.model.articulation_count = robots
    backend.solver._serial_kernel_block_dim = width
    monkeypatch.setattr(native, "NativeManagerMDP2Env", Mock(return_value=env))
    make_mdp_env(task, cfg, "mdp2")
    assert backend.solver._serial_kernel_block_dim == expected
    if task == "Velocity-Flat-Go2W":
        assert cfg.sim.physics.collision_cfg is None


def test_mdp2_preserves_external_runtime(manager_task, capsys):
    cfg = SimpleNamespace(sim=SimpleNamespace(physics=None))
    with pytest.raises(ValueError, match="Newton"):
        apply_mdp_backend(cfg, "mdp2")
    creator = Mock()
    gym.spec(manager_task).kwargs["mdp2_env_entry_point"] = creator
    assert make_mdp_env(manager_task, cfg, "mdp2") is creator.return_value
    message = capsys.readouterr().out
    assert "Registered MDP2 environment" in message and "Isaac Lab MDP2RLEnv" not in message
    creator.assert_called_once_with(cfg=cfg)
    creator.side_effect = UnsupportedNativeTerm("external lifecycle")
    with pytest.raises(UnsupportedNativeTerm, match="external lifecycle"):
        make_mdp_env(manager_task, cfg, "mdp2")
