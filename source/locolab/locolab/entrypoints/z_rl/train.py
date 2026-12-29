# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Script to train RL agent with Z-RL."""

from __future__ import annotations


def main(*, add_arguments=None, configure=None):
    """Train with Z-RL using the process command line.

    Args:
        add_arguments: Optional callback ``(parser)`` to extend the CLI before parsing.
        configure: Optional callback ``(args, env_cfg, agent_cfg)`` to mutate configs
            after CLI overrides, before seed/device setup and simulation startup.
    """
    import argparse
    import sys

    from locolab.entrypoints.common.cli import add_train_args, parse_task_args
    from locolab.utils.mdp2.backend import apply_mdp_backend
    from locolab.utils.remote_checkpoint import download_remote_checkpoint
    from locolab.utils.startup import (
        TRAIN_NUM_STAGES,
        apply_motion_file_override,
        loading_screen,
        prepend_motion_file_hydra_override,
        report_run_summary,
        set_motion_run_name,
    )

    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_rl.entrypoints import common

    from . import cli_args

    # add argparse arguments
    parser = argparse.ArgumentParser(description="Train an RL agent with Z-RL.")
    add_train_args(parser, agent_default="z_rl_cfg_entry_point")
    parser.add_argument(
        "--teacher_checkpoint", type=str, default=None,
        help="Teacher checkpoint required for new distillation runs; optionally replace the teacher when resuming.",
    )
    # append Z-RL cli arguments
    cli_args.add_z_rl_args(parser)
    # append simulation launcher cli args
    add_launcher_args(parser)

    if add_arguments is not None:
        add_arguments(parser)

    args_cli, hydra_args = parse_task_args(parser)

    common.set_hydra_args(hydra_args)

    import os
    from datetime import datetime

    from isaaclab_tasks.utils import get_checkpoint_path
    from isaaclab_tasks.utils.hydra import resolve_task_config

    # debug mode with debugpy
    if args_cli.debug:
        # import typing; typing.TYPE_CHECKING = True
        import debugpy

        ip_address = ("0.0.0.0", 6789)
        print("Process: " + " ".join(sys.argv[:]))
        print("Is waiting for attach at address: %s:%d" % ip_address, flush=True)
        debugpy.listen(ip_address)
        debugpy.wait_for_client()
        debugpy.breakpoint()

    motion_overrides = prepend_motion_file_hydra_override(args_cli.motion_file, hydra_args, task=args_cli.task)
    env_cfg, agent_cfg = resolve_task_config(args_cli.task, args_cli.agent, overrides=motion_overrides)
    env_cfg = apply_mdp_backend(env_cfg, args_cli.mdp_backend)
    # override configurations with non-hydra CLI arguments
    agent_cfg = cli_args.update_z_rl_cfg(agent_cfg, args_cli)

    common.apply_env_overrides(args_cli, env_cfg)
    apply_motion_file_override(env_cfg, args_cli.motion_file)
    agent_cfg.max_iterations = (
        args_cli.max_iterations if args_cli.max_iterations is not None else agent_cfg.max_iterations
    )

    if configure is not None:
        configure(args_cli, env_cfg, agent_cfg)

    # for teacher-student distillation, teacher checkpoint is required for new runs, optional for resuming a student
    if args_cli.teacher_checkpoint and agent_cfg.class_name != "DistillationRunner":
        raise ValueError("--teacher_checkpoint requires a distillation task.")
    if agent_cfg.class_name == "DistillationRunner" and not agent_cfg.resume and not args_cli.teacher_checkpoint:
        raise ValueError("New distillation runs require --teacher_checkpoint; use --resume to restore a student.")

    # set the environment seed
    # note: certain randomizations occur in the environment initialization so we set the seed here
    env_cfg.seed = agent_cfg.seed
    env_cfg.sim.device = args_cli.device if args_cli.device is not None else env_cfg.sim.device
    # check for invalid combination of CPU device with distributed training
    if args_cli.distributed and args_cli.device is not None and "cpu" in args_cli.device:
        raise ValueError(
            "Distributed training is not supported when using CPU device. "
            "Please use GPU device (e.g., --device cuda) for distributed training."
        )

    # multi-gpu training configuration. launch_simulation assigns the rank device.
    if args_cli.distributed:
        local_rank = int(os.environ.get("LOCAL_RANK", "0"))
        seed = agent_cfg.seed + local_rank
        env_cfg.seed = seed
        agent_cfg.seed = seed

    # specify directory for logging experiments
    log_root_path = os.path.join("logs", "z_rl", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Logging experiment in directory: {log_root_path}")
    # specify directory for logging runs: {time-stamp}_{run_name}
    log_dir = args_cli.run_timestamp or datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    # The Ray Tune workflow extracts experiment name using the logging line below, hence, do not
    # change it (see PR #2346, comment-2819298849)
    print(f"Exact experiment name requested from command line: {log_dir}")

    common.pre_launch_video_config(env_cfg, args_cli)

    # save resume path before creating a new log_dir
    resume_path = None
    if agent_cfg.resume:
        resume_path = download_remote_checkpoint(agent_cfg.load_checkpoint, os.path.join(log_root_path, "remote"))
        if resume_path is None:
            resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run, agent_cfg.load_checkpoint)
        restore = getattr(env_cfg, "restore_checkpoint", None)
        if restore is not None:
            restore(resume_path, hydra_args)

    with (
        common.scoped_torch_backend_flags(
            cuda_matmul_allow_tf32=True, cudnn_allow_tf32=True, cudnn_deterministic=False, cudnn_benchmark=False
        ),
        loading_screen(args_cli, num_stages=TRAIN_NUM_STAGES) as screen,
    ):
        screen.stage("Launching simulation")
        with launch_simulation(env_cfg, args_cli):
            set_motion_run_name(env_cfg, agent_cfg, args_cli.mdp_backend)
            log_dir = os.path.join(log_root_path, f"{log_dir}_{agent_cfg.run_name}")
            env_cfg.log_dir = log_dir
            common.apply_video_recording(env_cfg, log_dir, args_cli, subdir="train")
            if args_cli.distributed:
                agent_cfg.device = env_cfg.sim.device
            report_run_summary(screen, args_cli, env_cfg, library="z_rl", action="train")
            _train(args_cli, env_cfg, agent_cfg, log_dir, resume_path, screen)


def _configure_curriculum_checkpoint(runner, env, *, resume, mdp_backend):
    from locolab.utils.curriculum import curriculum_state, restore_curriculum, resume_field_paths

    # Z-RL carries infos into the next save, including stale fields from terms now disabled.
    infos = getattr(runner, "checkpoint_infos", {}) if resume else {}
    state = infos.pop("curriculum", None)
    native_state = infos.pop("mdp2_curriculum", None)
    if hasattr(env, "groups"):
        if not any(
            field.checkpoint for group in env.groups.values() for op in group.mdp.term_ops for field in op.state.values()
        ):
            return
        if native_state:
            for name, group in env.groups.items():
                if name in native_state:
                    group.restore(native_state[name])
            env.reset()
        key = "mdp2_curriculum"

        def snapshot():
            return {name: group.checkpoint() for name, group in env.groups.items()}

    elif getattr(env, "native_execution", False) and env.curriculum_manager.active_terms and not resume_field_paths(env):
        if native_state:
            env.restore(native_state)
            env.reset()
        key, snapshot = "mdp2_curriculum", env.checkpoint
    else:
        paths = resume_field_paths(env)
        if not paths:
            return
        if state:
            restore_curriculum(env, paths, state, mdp_backend)
        key = "curriculum"

        def snapshot():
            return curriculum_state(env, paths)

    # Z-RL calls save() for both periodic and final checkpoints. Read the live values each time.
    save = runner.save

    def save_with_curriculum(path, infos=None):
        save(path, infos={**(infos or {}), key: snapshot()})

    runner.save = save_with_curriculum


def _train(args_cli, env_cfg, agent_cfg, log_dir, resume_path, screen):
    """Run training after the simulation runtime has started."""
    import os
    import time

    from locolab.utils.mdp2.backend import make_mdp_env, wrap_z_rl_env
    from z_rl.runners import DistillationRunner, OnPolicyRunner
    from z_rl.runners.model_based_runner import ModelBasedRunner

    from isaaclab.utils.io import dump_yaml

    start_time = time.time()
    screen.stage("Creating environment")
    env = make_mdp_env(args_cli.task, env_cfg, args_cli.mdp_backend)
    env = wrap_z_rl_env(env, clip_actions=agent_cfg.clip_actions)

    screen.stage("Preparing agent")
    # create runner from z-rl
    if agent_cfg.class_name == "OnPolicyRunner":
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)
    elif agent_cfg.class_name == "DistillationRunner":
        runner = DistillationRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)
    elif agent_cfg.class_name == "ModelBasedRunner":
        runner = ModelBasedRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)
    elif ":" in agent_cfg.class_name:
        from isaaclab.utils.string import string_to_callable

        runner_class = string_to_callable(agent_cfg.class_name)
        runner = runner_class(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)
    else:
        raise ValueError(f"Unsupported runner class: {agent_cfg.class_name}")

    # write git state to logs
    runner.add_git_repo_to_log(__file__)
    runner.add_git_repo_to_log(os.getcwd())

    # load the checkpoint
    if agent_cfg.resume:
        print(f"[INFO]: Loading model checkpoint from: {resume_path}")
        # load previously trained model
        runner.load(resume_path)

    _configure_curriculum_checkpoint(runner, env.unwrapped, resume=agent_cfg.resume, mdp_backend=args_cli.mdp_backend)

    # load the teacher checkpoint if specified
    if args_cli.teacher_checkpoint:
        teacher_path = os.path.abspath(os.path.expanduser(args_cli.teacher_checkpoint))
        # Fresh runs use the algorithm's teacher-to-student initialization. Resumes only replace the teacher.
        load_cfg = {"teacher": True, "iteration": False} if agent_cfg.resume else None
        runner.load(teacher_path, load_cfg=load_cfg)
        runner.checkpoint_infos["teacher_checkpoint"] = teacher_path

    # print teacher checkpoint path
    if agent_cfg.class_name == "DistillationRunner":
        teacher_source = runner.checkpoint_infos.get("teacher_checkpoint")
        if agent_cfg.resume and not args_cli.teacher_checkpoint:
            print(f"[Teacher Checkpoint]: Teacher loaded from saved student checkpoint: {resume_path}")
        print(f"[Teacher Checkpoint]: Teacher loaded from: {teacher_source or 'unknown'}")
        dump_yaml(
            os.path.join(log_dir, "params", "checkpoint_sources.yaml"),
            {
                "training_checkpoint": resume_path,
                "teacher_checkpoint": teacher_source,
            },
        )

    # dump the configuration into log-directory
    dump_yaml(os.path.join(log_dir, "params", "env.yaml"), env_cfg)
    dump_yaml(os.path.join(log_dir, "params", "agent.yaml"), agent_cfg)

    # enable cprofile
    if args_cli.cprofile:
        import cProfile

        cprofile = cProfile.Profile()
        print(
            "Profiling enabled, a .profile file will be saved in the log directory after the program successfully"
            " finished."
        )
        cprofile.enable()

    screen.close()
    runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)

    print(f"Training time: {round(time.time() - start_time, 2)} seconds")

    # disable cprofile and save stats
    if args_cli.cprofile:
        cprofile.disable()
        cprofile.dump_stats(os.path.join(log_dir, "cprofile_stats.profile"))

    # close the simulator
    env.close()


if __name__ == "__main__":
    main()
