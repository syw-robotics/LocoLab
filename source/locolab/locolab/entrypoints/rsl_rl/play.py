# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Script to play a checkpoint if an RL agent from RSL-RL."""

from __future__ import annotations


def main(*, add_arguments=None, configure=None):
    """Play with RSL-RL using the process command line.

    Args:
        add_arguments: Optional callback ``(parser)`` to extend the CLI before parsing.
        configure: Optional callback ``(args, env_cfg, agent_cfg)`` to mutate configs
            after CLI overrides, before seed/device setup and simulation startup.
    """
    import argparse
    import os

    from locolab.entrypoints.common.cli import add_play_args
    from locolab.entrypoints.common.playback import resolve_play_config
    from locolab.utils.startup import (
        PLAY_NUM_STAGES,
        loading_screen,
        report_run_summary,
        restore_motion_file,
    )
    from locolab.utils.viewer import add_play_viewer_args, prepare_play_viewer

    from isaaclab.app import add_launcher_args, launch_simulation  # isort: skip

    from isaaclab_rl.entrypoints import common

    from . import cli_args

    # add argparse arguments
    parser = argparse.ArgumentParser(description="Play a checkpoint with RSL-RL.")
    add_play_args(parser, agent_default="rsl_rl_cfg_entry_point")
    # for viser remote web viewer
    add_play_viewer_args(parser)
    # append RSL-RL cli arguments
    cli_args.add_rsl_rl_args(parser)
    # append simulation launcher cli args
    add_launcher_args(parser)
    # parse the arguments
    from isaaclab_tasks.utils.hydra import setup_preset_cli

    if add_arguments is not None:
        add_arguments(parser)

    args_cli, hydra_args = setup_preset_cli(parser)
    common.set_hydra_args(hydra_args)

    from isaaclab.utils.assets import retrieve_file_path

    from isaaclab_rl.rsl_rl import RslRlBaseRunnerCfg
    from isaaclab_rl.utils.pretrained_checkpoint import get_published_pretrained_checkpoint

    from isaaclab_tasks.utils import get_checkpoint_path

    env_cfg, agent_cfg = resolve_play_config(args_cli, hydra_args)
    train_task_name = common.normalize_task_name(args_cli.task).removesuffix("-Play")

    # override configurations with non-hydra CLI arguments
    agent_cfg: RslRlBaseRunnerCfg = cli_args.update_rsl_rl_cfg(agent_cfg, args_cli)

    if configure is not None:
        configure(args_cli, env_cfg, agent_cfg)

    # set the environment seed
    # note: certain randomizations occur in the environment initialization so we set the seed here
    env_cfg.seed = agent_cfg.seed
    env_cfg.sim.device = args_cli.device if args_cli.device is not None else env_cfg.sim.device

    # specify directory for logging experiments
    log_root_path = os.path.join("logs", "rsl_rl", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Loading experiment from directory: {log_root_path}")
    if args_cli.use_pretrained_checkpoint:
        resume_path = get_published_pretrained_checkpoint("rsl_rl", train_task_name)
        if not resume_path:
            print("[INFO] Unfortunately a pre-trained checkpoint is currently unavailable for this task.")
            return
    elif args_cli.checkpoint:
        resume_path = retrieve_file_path(args_cli.checkpoint)
    else:
        resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run, agent_cfg.load_checkpoint)

    restore_motion_file(env_cfg, resume_path, args_cli.motion_file, hydra_args)
    log_dir = os.path.dirname(resume_path)

    # set the log directory for the environment (works for all environment types)
    env_cfg.log_dir = log_dir

    # for viser remote web viewer
    prepare_play_viewer(args_cli, env_cfg)

    common.pre_launch_video_config(env_cfg, args_cli)

    with loading_screen(args_cli, num_stages=PLAY_NUM_STAGES) as screen:
        screen.stage("Launching simulation")
        with launch_simulation(env_cfg, args_cli):
            common.apply_video_recording(env_cfg, log_dir, args_cli, subdir="play", checkpoint_path=resume_path)
            report_run_summary(screen, args_cli, env_cfg, library="rsl_rl", action="play")
            _play(args_cli, env_cfg, agent_cfg, resume_path, screen)


def _play(args_cli, env_cfg, agent_cfg, resume_path, screen):
    """Play a checkpoint after the simulation runtime has started."""
    import os
    import time

    import torch
    from locolab.utils.mdp2.backend import make_mdp_env
    from locolab.utils.viewer import open_play_viewer
    from isaaclab_rl.entrypoints.common import video_playback_steps
    from rsl_rl.runners import DistillationRunner, OnPolicyRunner

    from isaaclab.envs import DirectMARLEnv, multi_agent_to_single_agent

    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    screen.stage("Creating environment")
    env = make_mdp_env(args_cli.task, env_cfg, args_cli.mdp_backend)

    if isinstance(env.unwrapped, DirectMARLEnv):
        env = multi_agent_to_single_agent(env)

    env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)

    screen.stage("Loading policy")
    print(f"[INFO]: Loading model checkpoint from: {resume_path}")
    # load previously trained model
    if agent_cfg.class_name == "OnPolicyRunner":
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    elif agent_cfg.class_name == "DistillationRunner":
        runner = DistillationRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    elif ":" in agent_cfg.class_name:
        from isaaclab.utils.string import string_to_callable

        runner_class = string_to_callable(agent_cfg.class_name)
        runner = runner_class(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    else:
        raise ValueError(f"Unsupported runner class: {agent_cfg.class_name}")
    runner.load(resume_path)

    # obtain the trained policy for inference
    policy = runner.get_inference_policy(device=env.unwrapped.device)

    if args_cli.studio_capture is not None:
        from locolab.utils.viewer.studio_play import capture_rollout

        screen.close()
        return capture_rollout(env, policy, args_cli)

    if getattr(args_cli, "evaluate", False):
        from locolab.entrypoints.common.playback import evaluate_policy

        screen.close()
        return evaluate_policy(env, policy)

    # export the trained policy to JIT and ONNX formats
    export_model_dir = os.path.join(os.path.dirname(resume_path), "exported")

    runner.export_policy_to_jit(path=export_model_dir, filename="policy.pt")
    runner.export_policy_to_onnx(path=export_model_dir, filename="policy.onnx")

    from locolab.utils.deployment import export_deployment

    export_deployment(env.unwrapped, os.path.join(export_model_dir, "policy.onnx"), agent_cfg.clip_actions)

    dt = env.unwrapped.step_dt

    screen.close()
    viewer = open_play_viewer(env, args_cli)

    obs = env.get_observations()
    video_steps = video_playback_steps(args_cli, env_cfg)
    # simulate environment
    try:
        while env.unwrapped.sim.is_running():
            start_time = time.time()
            # run everything in inference mode
            with torch.inference_mode():
                if viewer.apply_reset(env, policy.reset):
                    obs = env.get_observations()
                if not viewer.paused:
                    # agent stepping
                    actions = policy(obs)
                    # env stepping
                    obs, _, dones, _ = env.step(actions)
                    # reset recurrent states for episodes that have terminated
                    policy.reset(dones)
                    if video_steps is not None:
                        video_steps -= 1
                        if video_steps == 0:
                            break
            if viewer.after_step(obs):
                continue

            # time delay for real time evaluation
            sleep_time = dt - (time.time() - start_time)
            if args_cli.realtime and not viewer.paces and sleep_time > 0:
                time.sleep(sleep_time)
    finally:
        viewer.close()
        env.close()


if __name__ == "__main__":
    main()
