"""Task selection and first-episode evaluation shared by the playback entry points."""

import gymnasium as gym
import torch

from isaaclab_rl.entrypoints import common

from isaaclab_tasks.utils.hydra import resolve_task_config

from locolab.utils.mdp2.backend import apply_mdp_backend, is_native_mdp2
from locolab.utils.startup import apply_motion_file_override, prepend_motion_file_hydra_override


def _check_episode_limit(steps):
    # Manager play configs can exceed the int32 counter to disable timeouts.
    if steps > torch.iinfo(torch.int32).max:
        raise ValueError("--evaluate needs a bounded episode. Use --train_env_cfg or set env.episode_length_s.")


def resolve_play_config(args, hydra_args):
    """Select a registered play variant when available and let Hydra apply explicit overrides last."""
    task = args.task
    if not task:
        raise ValueError("Specify a task with --task.")
    if args.train_env_cfg:
        task = task.removesuffix("-Play")
    elif f"{common.normalize_task_name(task)}-Play" in gym.registry:
        task = f"{task}-Play"
    if task != args.task:
        print(f"[INFO] Using task: {task}")
        args.task = task

    overrides = prepend_motion_file_hydra_override(args.motion_file, hydra_args, task=task)
    cfg, agent = resolve_task_config(task, args.agent, play_mode=not args.train_env_cfg, overrides=overrides)
    apply_mdp_backend(cfg, args.mdp_backend)
    if args.evaluate and hasattr(cfg, "episode_length_s"):
        _check_episode_limit(cfg.episode_length_s / (cfg.sim.dt * cfg.decimation))
    if is_native_mdp2(cfg):
        if not args.train_env_cfg and isinstance(cfg.task.worlds, dict):
            cfg.scene.num_envs = sum(cfg.task.worlds.values())
    common.apply_env_overrides(args, cfg)
    apply_motion_file_override(cfg, args.motion_file)
    return cfg, agent


def evaluate_policy(env, policy):
    """Score each world's first episode, skipping policy export and the viewer loop."""
    try:
        from isaaclab_rl.entrypoints.backends.play_rsl_rl import score_policy

        from locolab.utils.mdp2.envs.evaluation import as_scoring_env

        scorer_env = as_scoring_env(env)
        if not hasattr(scorer_env.unwrapped, "termination_manager"):
            raise ValueError("--evaluate requires a manager-based or MDP2 environment.")
        _check_episode_limit(scorer_env.unwrapped.max_episode_length)
        episodes, reward, seconds, endings = score_policy(scorer_env, policy)
        print(f"[Evaluation] {episodes} episodes, mean reward {reward:.3f}, mean duration {seconds:.3f} s")
        for name, fraction in endings.items():
            print(f"  {name}: {fraction:.2%}")
    finally:
        env.close()
