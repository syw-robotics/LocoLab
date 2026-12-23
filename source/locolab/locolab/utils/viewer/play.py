# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Common play loop interface for optional browser viewers."""

from __future__ import annotations

import argparse
import math
from pathlib import Path


class _IdlePlayViewer:
    """Stand-in when neither viewer was requested."""

    paused = False
    paces = False

    def apply_reset(self, env, reset_policy) -> bool:
        return False

    def after_step(self, observations=None) -> bool:
        return False

    def close(self) -> None:
        return None


def add_play_viewer_args(parser: argparse.ArgumentParser) -> None:
    """The play loop has one owner for pause, reset and pacing."""
    viewers = parser.add_mutually_exclusive_group()
    viewers.add_argument("--studio", action="store_true", help="Serve LocoLab Studio for presentation and recording.")
    parser.add_argument("--studio-host", default="127.0.0.1", help="Studio bind address.")
    parser.add_argument("--studio-port", type=int, default=8080, help="Studio starting port. Busy ports are skipped.")
    parser.add_argument("--studio-project", metavar="DIR", help="Read and save task settings in DIR/.locolab/studio.")
    viewers.add_argument(
        "--viser",
        action="store_true",
        default=False,
        help="Serve a Viser robot view for remote play. Off unless this flag is set.",
    )
    parser.add_argument("--viser-port", type=int, default=8080, help="Viser port. Used only with --viser.")
    parser.add_argument(
        "--viser-low-bandwidth",
        action="store_true",
        help="With --viser, limit scene updates and point counts for remote play.",
    )
    parser.add_argument(
        "--viser-cache-assets",
        action="store_true",
        help="With --viser, cache scene GLBs in the browser until the viewer server restarts.",
    )
    parser.add_argument(
        "--viser-host",
        type=str,
        default="0.0.0.0",
        help="Viser bind address. Used only with --viser. 0.0.0.0 prints http://localhost.",
    )


def prepare_play_viewer(args, env_cfg) -> None:
    """Keep a CPU copy of the terrain mesh when the viewer will draw it.

    Call this after the play config is finalized and before ``gym.make``.
    """
    capture = getattr(args, "studio_capture", None)
    if capture is None and (getattr(args, "studio_all", False) or getattr(args, "studio_layers", None)):
        raise ValueError("--studio-all and --studio-layers require --studio-capture.")
    if capture is not None:
        if not math.isfinite(capture) or capture <= 0:
            raise ValueError("--studio-capture needs a positive duration in seconds.")
        if any(getattr(args, name, False) for name in ("studio", "viser", "evaluate", "video")):
            raise ValueError("--studio-capture runs separately from --studio, --viser, --evaluate and --video.")
        if Path(args.studio_output).exists():
            raise FileExistsError(f"Choose a new --studio-output. Already exists: {args.studio_output}")
    elif not (getattr(args, "viser", False) or getattr(args, "studio", False)):
        return
    from .terrain import retain_terrain_mesh_for_viewer

    retain_terrain_mesh_for_viewer(env_cfg)


def open_play_viewer(env, args):
    """Open the viewer, or return an idle object with the same methods."""
    if getattr(args, "studio", False):
        from .studio_play import StudioPlayViewer

        return StudioPlayViewer(
            env,
            host=args.studio_host,
            port=args.studio_port,
            task_name=getattr(args, "task", None),
            project=getattr(args, "studio_project", None),
        )
    if not getattr(args, "viser", False):
        return _IdlePlayViewer()
    from .viser_play import ViserPlayViewer

    return ViserPlayViewer(
        env,
        host=args.viser_host,
        port=args.viser_port,
        task_name=getattr(args, "task", None),
        low_bandwidth=getattr(args, "viser_low_bandwidth", False),
        cache_assets=getattr(args, "viser_cache_assets", False),
    )
