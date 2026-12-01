# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Select the environment runtime without changing task registrations."""

import argparse


def add_mdp_backend_arg(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--mdp_backend",
        choices=("torch", "warp"),
        default="torch",
        help="Environment runtime: torch (default), or Warp for supported built-in and external tasks.",
    )


def apply_mdp_backend(env_cfg, backend: str):
    """Validate the selected runtime after resolving physics presets."""
    if backend == "torch":
        return env_cfg
    if backend != "warp":
        raise ValueError(f"Unknown MDP backend: {backend!r}")

    from isaaclab_newton.physics import NewtonCfg

    if not isinstance(env_cfg.sim.physics, NewtonCfg):
        raise ValueError("--mdp_backend warp requires Newton physics.")
    return env_cfg


def make_mdp_env(task: str, env_cfg, backend: str):
    """Construct the selected environment after simulation launch."""
    import gymnasium as gym

    if backend == "torch":
        return gym.make(task, cfg=env_cfg)
    if backend != "warp":
        raise ValueError(f"Unknown MDP backend: {backend!r}")
    if getattr(env_cfg, "video_recorders", None):
        raise ValueError("Video recording requires --mdp_backend torch.")
    from gymnasium.envs.registration import load_env_creator
    from isaaclab_experimental.envs import MDP2RLEnv

    from isaaclab.envs import ManagerBasedRLEnv

    spec = gym.spec(task)
    entry_point = spec.kwargs.get("mdp2_env_entry_point", spec.entry_point)
    creator = load_env_creator(entry_point) if isinstance(entry_point, str) else entry_point
    if creator is ManagerBasedRLEnv:
        from .env import ManagerTaskMDP2Env

        creator = ManagerTaskMDP2Env
    elif "mdp2_env_entry_point" not in spec.kwargs and not (
        isinstance(creator, type) and issubclass(creator, MDP2RLEnv)
    ):
        raise ValueError(f"{task} needs an mdp2_env_entry_point for its custom step/reset lifecycle.")
    return creator(cfg=env_cfg)


def wrap_z_rl_env(env, clip_actions):
    """Use the task wrapper when it supplies additional learner data."""
    wrap = getattr(env.unwrapped.cfg, "wrap_z_rl_env", None)
    if wrap is not None:
        return wrap(env, clip_actions)
    from z_rl.adaptor.isaaclab import ZRlVecEnvWrapper

    return ZRlVecEnvWrapper(env, clip_actions=clip_actions)
