# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Script to play a checkpoint if an RL agent from Z-RL."""

from __future__ import annotations


def main(*, add_arguments=None, configure=None, wrap_env=None, export_onnx=None):
    """Play with Z-RL using the process command line.

    Args:
        add_arguments: Optional callback ``(parser)`` to extend the CLI before parsing.
        configure: Optional callback ``(args, env_cfg, agent_cfg)`` to mutate configs
            after CLI overrides, before seed/device setup and simulation startup.
        wrap_env: Optional callback ``(args, env)`` to wrap the playback environment.
        export_onnx: Optional callback ``(runner, policy, path)`` to export project
            artifacts instead of the default ONNX/deployment bundle, then exit.
    """
    import argparse

    from locolab.entrypoints.common.cli import add_play_args
    from locolab.entrypoints.common.playback import resolve_play_config
    from locolab.utils.remote_checkpoint import download_remote_checkpoint
    from locolab.utils.startup import (
        PLAY_NUM_STAGES,
        loading_screen,
        report_run_summary,
        restore_motion_file,
    )
    from locolab.utils.viewer import add_play_viewer_args, prepare_play_viewer

    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_rl.entrypoints import common

    from . import cli_args

    # add argparse arguments
    parser = argparse.ArgumentParser(description="Play a checkpoint with Z-RL.")
    add_play_args(parser, agent_default="z_rl_cfg_entry_point")
    parser.add_argument("--export_jit", action="store_true", default=False, help="Export policy as a JIT model.")
    parser.add_argument("--export_onnx", action="store_true", default=False, help="Export ONNX and unitree-deploy deployment files.")
    # for viser remote web viewer
    add_play_viewer_args(parser)
    # append Z-RL cli arguments
    cli_args.add_z_rl_args(parser)
    # append simulation launcher cli args
    add_launcher_args(parser)
    # parse the arguments
    from isaaclab_tasks.utils.hydra import setup_preset_cli

    if add_arguments is not None:
        add_arguments(parser)

    args_cli, hydra_args = setup_preset_cli(parser)
    common.set_hydra_args(hydra_args)

    import os

    from isaaclab.utils.assets import retrieve_file_path

    from z_rl.adaptor.isaaclab import ZRlBaseRunnerCfg
    from isaaclab_rl.utils.pretrained_checkpoint import get_published_pretrained_checkpoint

    from isaaclab_tasks.utils import get_checkpoint_path

    env_cfg, agent_cfg = resolve_play_config(args_cli, hydra_args)
    train_task_name = common.normalize_task_name(args_cli.task).removesuffix("-Play")

    # override configurations with non-hydra CLI arguments
    agent_cfg: ZRlBaseRunnerCfg = cli_args.update_z_rl_cfg(agent_cfg, args_cli)

    if configure is not None:
        configure(args_cli, env_cfg, agent_cfg)

    # set the environment seed
    # note: certain randomizations occur in the environment initialization so we set the seed here
    env_cfg.seed = agent_cfg.seed
    env_cfg.sim.device = args_cli.device if args_cli.device is not None else env_cfg.sim.device

    if not args_cli.train_env_cfg and hasattr(getattr(env_cfg, "curriculum", None), "terrain_levels"):
        terrain_params = env_cfg.curriculum.terrain_levels.params
        if "log_by_terrain_type" in terrain_params:
            terrain_params["log_by_terrain_type"] = False
        #  env_cfg.scene.terrain.terrain_generator.num_cols = 20
        num_terrains = len(env_cfg.scene.terrain.terrain_generator.sub_terrains)
        env_cfg.scene.terrain.terrain_generator.num_cols = num_terrains
        equal_proportion = 1.0 / num_terrains
        for terrain_cfg in env_cfg.scene.terrain.terrain_generator.sub_terrains.values():
            terrain_cfg.proportion = equal_proportion

    # specify directory for logging experiments
    log_root_path = os.path.join("logs", "z_rl", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Loading experiment from directory: {log_root_path}")
    load_cfg = None
    if args_cli.use_pretrained_checkpoint:
        resume_path = get_published_pretrained_checkpoint("z_rl", train_task_name)
        if not resume_path:
            print("[INFO] Unfortunately a pre-trained checkpoint is currently unavailable for this task.")
            return
    elif args_cli.checkpoint and (
        remote_path := download_remote_checkpoint(args_cli.checkpoint, os.path.join(log_root_path, "remote"))
    ):
        # Run URLs select the latest uploaded model; append #model_1000.pt to pin one.
        resume_path = remote_path
    elif args_cli.load_run:
        checkpoint = args_cli.checkpoint if args_cli.checkpoint is not None else "model_.*.pt"
        if os.path.isabs(args_cli.load_run) or os.sep in args_cli.load_run:
            resume_path = get_checkpoint_path(os.path.dirname(args_cli.load_run), os.path.basename(args_cli.load_run), checkpoint)
        else:
            resume_path = get_checkpoint_path(log_root_path, args_cli.load_run, checkpoint)
    elif args_cli.checkpoint:
        resume_path = retrieve_file_path(args_cli.checkpoint)
    else:
        try:
            resume_path = get_checkpoint_path(log_root_path, ".*", "model_.*.pt")
        except ValueError:
            load_cfg = getattr(agent_cfg, "load_cfg", None)
            if os.path.isabs(agent_cfg.load_run) or os.sep in agent_cfg.load_run:
                resume_path = get_checkpoint_path(
                    os.path.dirname(agent_cfg.load_run), os.path.basename(agent_cfg.load_run), agent_cfg.load_checkpoint
                )
            else:
                resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run, agent_cfg.load_checkpoint)

    restore_motion_file(env_cfg, resume_path, args_cli.motion_file, hydra_args)
    restore = getattr(env_cfg, "restore_checkpoint", None)
    if restore is not None:
        project_load_cfg = restore(resume_path, hydra_args, for_play=not args_cli.train_env_cfg)
        if load_cfg is None:
            load_cfg = project_load_cfg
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
            report_run_summary(screen, args_cli, env_cfg, library="z_rl", action="play")
            _play(
                args_cli, env_cfg, agent_cfg, resume_path, load_cfg, screen,
                wrap_env=wrap_env, export_onnx=export_onnx,
            )


def _play(args_cli, env_cfg, agent_cfg, resume_path, load_cfg, screen, *, wrap_env=None, export_onnx=None):
    """Play a checkpoint after the simulation runtime has started."""
    import os
    import time

    import torch
    from locolab.utils.mdp2.backend import make_mdp_env, wrap_z_rl_env
    from locolab.utils.viewer import open_play_viewer
    from isaaclab_rl.entrypoints.common import video_playback_steps
    from z_rl.runners import DistillationRunner, OnPolicyRunner
    from z_rl.runners.model_based_runner import ModelBasedRunner

    screen.stage("Creating environment")
    env = make_mdp_env(args_cli.task, env_cfg, args_cli.mdp_backend)
    env = wrap_z_rl_env(env, clip_actions=agent_cfg.clip_actions)

    screen.stage("Loading policy")
    print(f"[INFO]: Loading model checkpoint from: {resume_path}")
    # load previously trained model
    if agent_cfg.class_name == "OnPolicyRunner":
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    elif agent_cfg.class_name == "DistillationRunner":
        runner = DistillationRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    elif agent_cfg.class_name == "ModelBasedRunner":
        runner = ModelBasedRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    elif ":" in agent_cfg.class_name:
        from isaaclab.utils.string import string_to_callable

        runner_class = string_to_callable(agent_cfg.class_name)
        runner = runner_class(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    else:
        raise ValueError(f"Unsupported runner class: {agent_cfg.class_name}")
    runner.load(resume_path, load_cfg=load_cfg)

    # print teacher checkpoint path
    if agent_cfg.class_name == "DistillationRunner":
        print(f"[Teacher Checkpoint]: Teacher loaded from saved student checkpoint: {resume_path}")
        teacher_source = runner.checkpoint_infos.get("teacher_checkpoint")
        print(f"[Teacher Checkpoint]: Teacher loaded from: {teacher_source or 'unknown'}")

    # obtain the trained policy for inference
    policy = runner.get_inference_policy(device=env.unwrapped.device)

    if args_cli.studio_capture is not None:
        from locolab.utils.viewer.studio_play import capture_rollout

        screen.close()
        return capture_rollout(wrap_env(args_cli, env) if wrap_env else env, policy, args_cli)

    if getattr(args_cli, "evaluate", False):
        from locolab.entrypoints.common.playback import evaluate_policy

        screen.close()
        if wrap_env is not None:
            env = wrap_env(args_cli, env)
        return evaluate_policy(env, policy)

    # export the trained policy only when requested
    if args_cli.export_jit:
        export_model_dir = os.path.join(os.path.dirname(resume_path), "exported")
        runner.export_policy_to_jit(path=export_model_dir, filename="policy.pt")
    if args_cli.export_onnx:
        export_model_dir = os.path.join(os.path.dirname(resume_path), "exported")
        if export_onnx is not None:
            try:
                export_onnx(runner, policy, export_model_dir)
            finally:
                env.close()
            return
        default_device = torch.get_default_device()
        try:
            torch.set_default_device("cpu")
            runner.export_policy_to_onnx(path=export_model_dir, filename="policy.onnx")
        finally:
            torch.set_default_device(default_device)

    if args_cli.export_onnx:
        from locolab.utils.deployment import export_deployment

        export_deployment(env.unwrapped, os.path.join(export_model_dir, "policy.onnx"), agent_cfg.clip_actions)

    if wrap_env is not None:
        env = wrap_env(args_cli, env)

    # A headless MDP2SplitEnv owns one simulation per group.
    sim = getattr(env.unwrapped, "sim", None)
    if sim is None:
        if args_cli.studio or args_cli.viser:
            env.close()
            raise ValueError("Split simulation groups are headless. Omit --train_env_cfg for interactive playback.")
        sim = next(iter(env.unwrapped.groups.values())).sim
    dt = env.unwrapped.step_dt
    screen.close()
    viewer = open_play_viewer(env, args_cli)

    # reset environment
    obs = env.get_observations()
    video_steps = video_playback_steps(args_cli, env_cfg)
    # simulate environment
    try:
        while sim.is_running():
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

            # -------------------- Print Data for Debugging --------------------
            # example:
            #  robot = env.unwrapped.scene["robot"]
            #  torso_body_id = robot.body_names.index("torso_link")
            #  base_body_id = robot.body_names.index("base_link")
            #  pelvis_body_id = robot.body_names.index("pelvis")
            #  print("base_link height (env 0-10):", robot.data.body_pos_w[:11, base_body_id, 2])
            #  print("torso_link height (env 0-10):", robot.data.body_pos_w[:11, torso_body_id, 2])
            #  print("pelvis height (env 0-10):", robot.data.body_pos_w[:11, pelvis_body_id, 2])
            # -------------------- Print Data for Debugging --------------------

            # time delay for real time evaluation
            sleep_time = dt - (time.time() - start_time)
            if args_cli.realtime and not viewer.paces and sleep_time > 0:
                time.sleep(sleep_time)
    finally:
        viewer.close()
        env.close()


if __name__ == "__main__":
    main()
