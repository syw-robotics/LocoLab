# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Select the environment runtime without changing task registrations."""

import argparse
import copy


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


def is_native_mdp2(env_cfg) -> bool:
    """Avoid importing the experimental runtime for ordinary manager tasks."""
    if not hasattr(env_cfg, "task"):
        return False
    from isaaclab_experimental.envs import MDP2RLEnvCfg

    return isinstance(env_cfg, MDP2RLEnvCfg)


def apply_mdp_backend(env_cfg, backend: str):
    """Validate the selected runtime after resolving physics presets."""
    if backend == "torch":
        if is_native_mdp2(env_cfg):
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
    import gymnasium as gym

    from locolab.utils.physics import NablaSolverCfg

    if hasattr(env_cfg, "sim") and isinstance(getattr(env_cfg.sim.physics, "solver_cfg", None), NablaSolverCfg):
        from locolab.utils.terrains.locolab_terrains import HfFlatRoughTerrainCfg

        # Only the standard Flat tasks' noisy ground may be replaced by the compiled plane.
        terrain = env_cfg.scene.terrain
        if terrain.terrain_type != "plane":
            generator = terrain.terrain_generator
            if (
                terrain.terrain_type != "generator"
                or generator is None
                or set(generator.sub_terrains) != {"flat_rough"}
                or not isinstance(generator.sub_terrains["flat_rough"], HfFlatRoughTerrainCfg)
            ):
                raise ValueError(f"newton_nabla does not support rough terrain for {task}. Use newton_mjwarp.")
            print("[Nabla] Using a plane in place of the generated flat terrain.", flush=True)
            terrain.terrain_type = "plane"
            terrain.terrain_generator = None
    if getattr(env_cfg, "patr", False):
        env_cfg = copy.deepcopy(env_cfg)
        env_cfg.enable_patr()
    if backend == "torch":
        env = gym.make(task, cfg=env_cfg)
        if getattr(env.unwrapped.scene.terrain, "ground_mesh", None) is not None:
            from .envs.height_scanner import bind_ground_scanners

            bind_ground_scanners(env.unwrapped.scene)
        return env
    if backend != "mdp2":
        raise ValueError(f"Unknown MDP backend: {backend!r}")
    from gymnasium.envs.registration import load_env_creator
    from isaaclab_experimental.envs import MDP2RLEnv, MDP2SplitEnv

    from isaaclab.envs import ManagerBasedRLEnv

    spec = gym.spec(task)
    entry_point = spec.kwargs.get("mdp2_env_entry_point", spec.entry_point)
    creator = load_env_creator(entry_point) if isinstance(entry_point, str) else entry_point
    if creator is MDP2SplitEnv:
        worlds = env_cfg.task.worlds
        if worlds is not None and not isinstance(worlds, dict):
            raise ValueError('Use a quoted mapping such as \'env.task.worlds={"walk":6,"stand":2}\'.')
        if env_cfg.scene.num_envs < len(env_cfg.task.subtasks) or (worlds and min(worlds.values()) < 1):
            raise ValueError("Every MDP2 split group needs at least one environment.")
        if env_cfg.sim.visualizer_cfgs or env_cfg.video_recorders:
            raise ValueError("MDP2SplitEnv training is headless. Use play.py for visualization or video.")
        if getattr(env_cfg, "group_decimation", None):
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


def _make_manager_env(task, env_cfg):
    """Both LocoLab adapters inherit Isaac Lab's MDP2RLEnv."""
    from isaaclab_newton.physics import SteelSolverCfg

    from .envs.native import NativeManagerTaskEnv
    from .envs.steel import overlap_steel_contacts, size_steel_contact_buffer

    velocity_steel = task in (
        "Velocity-Flat-AS2",
        "Velocity-Flat-B2",
        "Velocity-Flat-G1",
        "Velocity-Flat-Go2",
        "Velocity-Rough-Go2",
        "Velocity-Flat-Go2W",
        "Velocity-Rough-Go2W",
    ) and isinstance(env_cfg.sim.physics.solver_cfg, SteelSolverCfg)
    # Go2W on a plane already has a smaller Newton contact buffer.
    if velocity_steel and task != "Velocity-Flat-Go2W":
        size_steel_contact_buffer(env_cfg)

    prefix = f"[MDP2] {task} | Isaac Lab MDP2RLEnv"
    try:
        env = NativeManagerTaskEnv(cfg=env_cfg)
    except UnsupportedNativeTerm as exc:
        print(
            f"{prefix} | fallback to LocoLab mdp2_compat\n"
            f"       {exc}\n"
            "       MDP2 runs physics, rewards and terminations. Managers handle commands, events and resets.",
            flush=True,
        )
    else:
        if velocity_steel:
            backend = env.sim.backend_manager.backend
            overlap_steel_contacts(backend)
            # Steel uses one thread per robot here. Spread small batches across more SMs before graph capture.
            if (
                getattr(backend.solver, "_serial_kernel_block_dim", None) == 256
                and backend.device.is_cuda
                and backend.model.articulation_count <= 32 * backend.device.sm_count
            ):
                backend.solver._serial_kernel_block_dim = 32
        print(
            f"{prefix} | native\n"
            "       LocoLab converted the manager config to mdp2.TaskCfg. Isaac Lab MDP2 runs the full control step.",
            flush=True,
        )
        return env

    from .envs.compat import ManagerTaskMDP2Env

    return ManagerTaskMDP2Env(cfg=env_cfg)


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
