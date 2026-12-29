# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Select the environment runtime without changing task registrations."""

import argparse


class UnsupportedNativeTerm(ValueError):
    """A valid manager feature that cannot be compiled into the native MDP2 task."""


def add_mdp_backend_arg(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--mdp_backend",
        choices=("torch", "mdp2"),
        default="torch",
        help=(
            "Torch managers (default) or Isaac Lab MDP2 with Newton. MDP2 selects native execution "
            "when supported and reports why it falls back to manager compatibility."
        ),
    )


def is_mdp2_cfg(env_cfg) -> bool:
    """Check how the task was authored. Manager configs can also run natively after conversion."""
    if not hasattr(env_cfg, "task"):
        return False
    from isaaclab_experimental.envs import MDP2RLEnvCfg

    return isinstance(env_cfg, MDP2RLEnvCfg)


def apply_mdp_backend(env_cfg, backend: str):
    """Validate the selected runtime after resolving physics presets."""
    if backend == "torch":
        if is_mdp2_cfg(env_cfg):
            raise ValueError("This native MDP2 task requires --mdp_backend mdp2.")
        return env_cfg
    if backend != "mdp2":
        raise ValueError(f"Unknown MDP backend: {backend!r}")

    from isaaclab_newton.physics import NewtonCfg

    if not isinstance(env_cfg.sim.physics, NewtonCfg):
        raise ValueError(f"--mdp_backend {backend} requires Newton physics.")
    return env_cfg


def make_mdp_env(task: str, env_cfg, backend: str):
    """Construct the selected environment after simulation launch."""
    from ..physics import NablaSolverCfg

    if hasattr(env_cfg, "sim") and isinstance(getattr(env_cfg.sim.physics, "solver_cfg", None), NablaSolverCfg):
        from ..physics.nabla import prepare_terrain

        prepare_terrain(task, env_cfg)

    if backend == "torch":
        return _make_torch_env(task, env_cfg)
    if backend == "mdp2":
        return _make_mdp2_env(task, env_cfg)
    raise ValueError(f"Unknown MDP backend: {backend!r}")


def _make_torch_env(task, env_cfg):
    import gymnasium as gym

    env = gym.make(task, cfg=env_cfg)
    if getattr(env.unwrapped.scene.terrain, "ground_mesh", None) is not None:
        from .sensors.height_scanner import bind_ground_scanners

        bind_ground_scanners(env.unwrapped.scene)
    return env


def _make_mdp2_env(task, env_cfg):
    """Only standard manager tasks need conversion. Registered MDP2 environments own their lifecycle."""
    import gymnasium as gym
    from gymnasium.envs.registration import load_env_creator
    from isaaclab_experimental.envs import MDP2RLEnv, MDP2SplitEnv

    from isaaclab.envs import ManagerBasedRLEnv

    spec = gym.spec(task)
    entry_point = spec.kwargs.get("mdp2_env_entry_point", spec.entry_point)
    creator = load_env_creator(entry_point) if isinstance(entry_point, str) else entry_point
    if creator is MDP2SplitEnv:
        from .envs.split_cfg import create_split_env

        creator = create_split_env
    elif getattr(env_cfg, "group_decimation", None):
        raise ValueError("Single-scene playback uses one control frequency. Set env.decimation instead.")
    elif creator is ManagerBasedRLEnv:
        return _make_manager_env(task, env_cfg)
    elif "mdp2_env_entry_point" not in spec.kwargs and not (
        isinstance(creator, type) and issubclass(creator, MDP2RLEnv)
    ):
        raise ValueError(f"{task} needs an mdp2_env_entry_point for its custom step/reset lifecycle.")
    env = creator(cfg=env_cfg)
    if type(env) is MDP2SplitEnv:
        route = f"Isaac Lab MDP2SplitEnv | native | {len(env.groups)} independent simulations"
    elif type(env) is MDP2RLEnv:
        route = "Isaac Lab MDP2RLEnv | native | one simulation"
    else:
        route = f"Registered MDP2 environment | {type(env).__module__}.{type(env).__name__}"
    print(f"[MDP2] {task} | {route}", flush=True)
    return env


# Keep solver tuning scoped to the velocity tasks it was measured on.
_VELOCITY_TASKS = (
    "Velocity-Flat-AS2",
    "Velocity-Flat-B2",
    "Velocity-Flat-G1",
    "Velocity-Flat-Go2",
    "Velocity-Rough-Go2",
    "Velocity-Flat-Go2W",
    "Velocity-Rough-Go2W",
)


def prepare_manager_physics(task, cfg):
    """Size scene buffers now and return the optimization to apply only after native conversion."""
    from isaaclab_newton.physics import MJWarpSolverCfg, SteelSolverCfg

    if task not in _VELOCITY_TASKS:
        return None
    solver = cfg.sim.physics.solver_cfg
    if isinstance(solver, SteelSolverCfg):
        from ..physics.steel import optimize_steel, size_steel_contact_buffer

        # Go2W on a plane already has a smaller Newton contact buffer.
        if task != "Velocity-Flat-Go2W":
            size_steel_contact_buffer(cfg)
        return optimize_steel
    if isinstance(solver, MJWarpSolverCfg):
        from ..physics.mjwarp import optimize_mjwarp

        return optimize_mjwarp
    return None


def _make_manager_env(task, env_cfg):
    """Fall back only for unsupported terms. Configuration and simulation errors must propagate."""
    from .envs.native import NativeManagerMDP2Env

    optimize = prepare_manager_physics(task, env_cfg)
    prefix = f"[MDP2] {task} | Isaac Lab MDP2RLEnv"
    try:
        env = NativeManagerMDP2Env(cfg=env_cfg)
    except UnsupportedNativeTerm as exc:
        print(
            f"{prefix} | fallback to LocoLab mdp2_compat\n"
            f"       {exc}\n"
            "       MDP2 runs physics, rewards and terminations. Managers handle commands, events and resets.",
            flush=True,
        )
    else:
        if optimize is not None:
            optimize(env.sim.backend_manager.backend)
        print(
            f"{prefix} | native\n"
            "       LocoLab converted the manager config to mdp2.TaskCfg. Isaac Lab MDP2 runs the full control step.",
            flush=True,
        )
        return env

    from .envs.compat import CompatManagerMDP2Env

    return CompatManagerMDP2Env(cfg=env_cfg)


def wrap_z_rl_env(env, clip_actions):
    """Use the task wrapper when it supplies additional learner data."""
    base = getattr(env, "unwrapped", env)
    wrap = getattr(base.cfg, "wrap_z_rl_env", None)
    if wrap is not None:
        return wrap(env, clip_actions)
    if not hasattr(base, "observation_manager"):
        from isaaclab_experimental.envs import MDP2RLEnv, MDP2SplitEnv

        if isinstance(base, (MDP2RLEnv, MDP2SplitEnv)):
            from .z_rl.vec_env import NativeMDP2VecEnv

            return NativeMDP2VecEnv(base, clip_actions)
    from z_rl.adaptor.isaaclab import ZRlVecEnvWrapper

    return ZRlVecEnvWrapper(env, clip_actions=clip_actions)
