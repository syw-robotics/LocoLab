"""Shared task arguments for Z-RL and RSL-RL."""

import argparse

from isaaclab_rl.entrypoints import common

from locolab.utils.mdp2.backend import add_mdp_backend_arg
from locolab.utils.startup import add_motion_file_arg


def parse_task_args(parser: argparse.ArgumentParser):
    """Explain unsupported Nabla selections before Hydra reports an unknown preset."""
    from isaaclab_tasks.utils.hydra import setup_preset_cli

    args, overrides = setup_preset_cli(parser)
    if args.task and {"physics=newton_nabla", "env.sim.physics=newton_nabla"}.intersection(overrides):
        if {"Rough", "Go2W"}.intersection(args.task.split("-")):
            raise ValueError(
                f"{args.task}: newton_nabla does not support rough terrain or Go2W. Use --physics newton_mjwarp."
            )
    return args, overrides


def _add_task_args(parser: argparse.ArgumentParser, agent_default: str, action: str) -> None:
    # Upstream preset help resolves --task before parsing the rest of the arguments.
    import locolab.tasks  # noqa: F401

    # The upstream all-in-one parsers also register the deprecated Warp frontend.
    common.add_video_args(parser, action=action)
    common.add_agent_arg(parser, agent_default=agent_default, help="RL agent configuration entry point.")
    parser.add_argument("--num_envs", type=int, help="Number of environments to simulate.")
    parser.add_argument("--task", help="Name of the task.")
    parser.add_argument("--seed", type=int, help="Seed used for the environment.")
    add_motion_file_arg(parser)
    add_mdp_backend_arg(parser)


def add_train_args(parser: argparse.ArgumentParser, *, agent_default: str) -> None:
    _add_task_args(parser, agent_default, "training")
    parser.add_argument("--max_iterations", type=int, help="RL policy training iterations.")
    parser.add_argument("--distributed", action="store_true", help="Run training with multiple GPUs or nodes.")
    parser.add_argument("--run_timestamp", help="Shared run folder timestamp for all distributed ranks.")
    parser.add_argument("--export_io_descriptors", action="store_true", help="Export IO descriptors.")
    parser.add_argument("--ray-proc-id", "-rid", type=int, help="Automatically configured by Ray integration.")
    parser.add_argument("--debug", action="store_true", help="Enable debug mode.")
    parser.add_argument("--cprofile", action="store_true", help="Enable cProfile.")


def add_play_args(parser: argparse.ArgumentParser, *, agent_default: str) -> None:
    _add_task_args(parser, agent_default, "playback")
    parser.add_argument(
        "--studio-capture", type=float, metavar="SECONDS", help="Capture environment 0 for offline Studio rendering and exit."
    )
    parser.add_argument("--studio-output", default="rollout.llstudio", help="Destination for --studio-capture.")
    parser.add_argument("--studio-all", action="store_true", help="Capture all environments instead of environment 0.")
    parser.add_argument("--studio-layers", metavar="NAMES", help="Capture comma-separated Studio debug layers or 'all'.")
    parser.add_argument("--train_env_cfg", action="store_true", help="Use the training task without play overrides.")
    parser.add_argument("--evaluate", action="store_true", help="Score the first episode of each environment and exit.")
    parser.add_argument("--use_pretrained_checkpoint", action="store_true", help="Use the published checkpoint.")
    parser.add_argument("--real-time", "--realtime", dest="realtime", action="store_true", help="Run in real time.")
