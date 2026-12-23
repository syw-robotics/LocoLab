# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from __future__ import annotations

import argparse
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from z_rl.adaptor.isaaclab.rl_cfg import ZRlBaseRunnerCfg


def add_z_rl_args(parser: argparse.ArgumentParser):
    """Add Z-RL arguments to the parser .

    Args:
        parser: The parser to add the arguments to.
    """
    # create a new argument group
    arg_group = parser.add_argument_group("z_rl", description="Arguments for Z-RL agent.")
    # -- experiment arguments
    arg_group.add_argument(
        "--experiment_name", type=str, default=None, help="Name of the experiment folder where logs will be stored."
    )
    arg_group.add_argument("--run_name", type=str, default=None, help="Run name suffix to the log directory.")
    # -- load arguments
    arg_group.add_argument("--resume", action="store_true", default=None, help="Whether to resume from a checkpoint.")
    arg_group.add_argument("--load_run", type=str, default=None, help="Name of the run folder to resume from.")
    arg_group.add_argument(
        "--checkpoint",
        type=str,
        default=None,
        help="Checkpoint path or W&B/Comet/Neptune/TrackNest run URL (play/resume; append #model_1000.pt to pin).",
    )
    # -- logger arguments
    arg_group.add_argument(
        "--logger",
        type=str,
        default=None,
        choices={"wandb", "tensorboard", "neptune", "swanlab", "comet", "trackio", "tracknest"},
        help="Logger module to use.",
    )
    arg_group.add_argument(
        "--log_project_name",
        type=str,
        default=None,
        help="Name of the logging project when using wandb, neptune, swanlab, comet, trackio, or tracknest.",
    )


def parse_z_rl_cfg(task_name: str, args_cli: argparse.Namespace) -> ZRlBaseRunnerCfg:
    """Parse configuration for Z-RL agent based on inputs.

    Args:
        task_name: The name of the environment.
        args_cli: The command line arguments.

    Returns:
        The parsed configuration for Z-RL agent based on inputs.
    """
    from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry

    # load the default configuration
    z_rl_cfg: ZRlBaseRunnerCfg = load_cfg_from_registry(task_name, "z_rl_cfg_entry_point")
    z_rl_cfg = update_z_rl_cfg(z_rl_cfg, args_cli)
    return z_rl_cfg


def update_z_rl_cfg(agent_cfg: ZRlBaseRunnerCfg, args_cli: argparse.Namespace):
    """Update configuration for Z-RL agent based on inputs.

    Args:
        agent_cfg: The configuration for Z-RL agent.
        args_cli: The command line arguments.

    Returns:
        The updated configuration for Z-RL agent based on inputs.
    """
    # override the default configuration with CLI arguments
    if getattr(args_cli, "device", None) is not None:
        agent_cfg.device = args_cli.device
    if getattr(getattr(agent_cfg, "algorithm", None), "use_cuda_graph", False) and (
        not str(agent_cfg.device).startswith("cuda")
        or getattr(args_cli, "distributed", False)
        or getattr(agent_cfg, "torch_compile_mode", None) is not None
    ):
        print("[Z-RL] Disabling PPO CUDA Graph. Capture requires a single GPU and torch_compile_mode=None.")
        agent_cfg.algorithm.use_cuda_graph = False
    if hasattr(args_cli, "seed") and args_cli.seed is not None:
        from isaaclab_rl.entrypoints.common import resolve_seed

        args_cli.seed = resolve_seed(args_cli.seed)
        agent_cfg.seed = args_cli.seed
    if args_cli.resume is not None:
        agent_cfg.resume = args_cli.resume
    if args_cli.load_run is not None:
        agent_cfg.load_run = args_cli.load_run
    if args_cli.checkpoint is not None:
        agent_cfg.load_checkpoint = args_cli.checkpoint
    if args_cli.experiment_name is not None:
        agent_cfg.experiment_name = args_cli.experiment_name
    if args_cli.run_name is not None:
        agent_cfg.run_name = args_cli.run_name
    if args_cli.logger is not None:
        if args_cli.logger == "tracknest":
            agent_cfg.logger = {
                "class_name": "TrackioLogWriter",
                "project_name": args_cli.log_project_name or agent_cfg.trackio_project,
                "use_tracknest": True,
            }
        else:
            agent_cfg.logger = args_cli.logger
    # set the project name for remote loggers
    if (
        isinstance(agent_cfg.logger, str)
        and agent_cfg.logger in {"wandb", "neptune", "swanlab", "comet", "trackio"}
        and args_cli.log_project_name
    ):
        agent_cfg.wandb_project = args_cli.log_project_name
        agent_cfg.neptune_project = args_cli.log_project_name
        agent_cfg.comet_project = args_cli.log_project_name
        agent_cfg.swanlab_project = args_cli.log_project_name
        agent_cfg.trackio_project = args_cli.log_project_name

    return agent_cfg
