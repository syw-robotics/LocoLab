# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Script to an environment with random action agent."""

import argparse

from locolab.utils.mdp2.backend import add_mdp_backend_arg, apply_mdp_backend, is_native_mdp2, make_mdp_env
from locolab.utils.viewer import add_play_viewer_args, open_play_viewer, prepare_play_viewer

from isaaclab.app import add_launcher_args, launch_simulation

from isaaclab_rl.entrypoints import common

# add argparse arguments
parser = argparse.ArgumentParser(description="Random agent for Isaac Lab environments.")
add_mdp_backend_arg(parser)
parser.add_argument("--num_envs", type=int, default=1, help="Number of environments to simulate.")
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument("--real-time", "--realtime", dest="realtime", action="store_true", help="Run in real time.")
add_play_viewer_args(parser)
# append simulation launcher cli args
add_launcher_args(parser)
parser.set_defaults(device=None)
import locolab.tasks  # noqa: F401
from isaaclab_tasks.utils.hydra import resolve_task_config, setup_preset_cli

args_cli, hydra_args = setup_preset_cli(parser)

common.set_hydra_args(hydra_args)

"""Rest everything follows."""

import gymnasium as gym
import time

import torch


def print_joint_order(env):
    """Print the joint order in observation and action spaces."""
    # Get the scene and robot asset
    scene = env.unwrapped.scene
    robot = scene["robot"]

    # Get joint names from the robot
    joint_names = robot.joint_names

    print("\n[Robot joints]")
    for idx, name in enumerate(joint_names):
        print(f"  {idx:2d}: {name}")

    observations = getattr(env.unwrapped, "observation_manager", None)
    if observations is None:
        return
    layout = observations.group_obs_term_layout.get("policy", {})
    if "joint_pos" in layout:
        asset = observations.cfg.policy.joint_pos.params.get("asset_cfg")
        ids = asset.joint_ids if asset is not None else slice(None)
        names = joint_names[ids] if isinstance(ids, slice) else [joint_names[i] for i in ids.tolist()]
        print("\n[Policy joint_pos columns, latest sample]")
        for col, name in zip(layout["joint_pos"][-1].tolist(), names, strict=True):
            print(f"  {col:2d}: {name}")

    actions = env.unwrapped.action_manager
    offset = 0
    for key in actions.active_terms:
        term = actions.get_term(key)
        print(f"\n[Action columns, {key}]")
        for idx, name in enumerate(term.action_names or [], start=offset):
            print(f"  {idx:2d}: {name}")
        offset += term.action_dim


def _noop_policy_reset(_dones) -> None:
    """Viser reset button hook; random agent has no policy state to clear."""


def main():
    """Random actions agent with Isaac Lab environment."""
    env_cfg, _ = resolve_task_config(args_cli.task, "", overrides=hydra_args)
    common.apply_env_overrides(args_cli, env_cfg)
    if args_cli.device is not None:
        env_cfg.sim.device = args_cli.device
    if hasattr(getattr(env_cfg, "curriculum", None), "terrain_levels"):
        env_cfg.curriculum.terrain_levels.params["log_by_terrain_type"] = False
        env_cfg.scene.terrain.max_init_terrain_level = None
        env_cfg.scene.terrain.debug_vis = True
        num_terrains = len(env_cfg.scene.terrain.terrain_generator.sub_terrains)
        env_cfg.scene.terrain.terrain_generator.num_cols = num_terrains
        equal_proportion = 1.0 / num_terrains
        for terrain_cfg in env_cfg.scene.terrain.terrain_generator.sub_terrains.values():
            terrain_cfg.proportion = equal_proportion

    env_cfg = apply_mdp_backend(env_cfg, args_cli.mdp_backend)
    prepare_play_viewer(args_cli, env_cfg)

    with launch_simulation(env_cfg, args_cli):
        # Native split tasks register a single viewable scene for interactive Gym clients.
        task = args_cli.task
        if is_native_mdp2(env_cfg) and f"{task}-Play" in gym.registry:
            task = f"{task}-Play"
        env = make_mdp_env(task, env_cfg, args_cli.mdp_backend)
        viewer = open_play_viewer(env, args_cli)

        print_joint_order(env)
        print(f"[INFO]: Gym observation space: {env.observation_space}")
        print(f"[INFO]: Gym action space: {env.action_space}")

        try:
            env.reset()
            dt = env.unwrapped.step_dt
            while env.unwrapped.sim.is_running():
                start_time = time.time()
                with torch.inference_mode():
                    viewer.apply_reset(env, _noop_policy_reset)
                    if not viewer.paused:
                        actions = 2 * torch.rand(env.action_space.shape, device=env.unwrapped.device) - 1
                        env.step(actions)
                if viewer.after_step():
                    continue
                if args_cli.realtime and not viewer.paces:
                    sleep_time = dt - (time.time() - start_time)
                    if sleep_time > 0:
                        time.sleep(sleep_time)
        finally:
            viewer.close()
            env.close()


if __name__ == "__main__":
    # run the main function
    main()
