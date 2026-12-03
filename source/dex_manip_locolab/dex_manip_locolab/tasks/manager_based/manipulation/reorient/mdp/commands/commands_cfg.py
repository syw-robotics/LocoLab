# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from dataclasses import MISSING

from isaaclab.utils import configclass

from isaaclab_tasks.core.reorient.mdp import ReorientCommandCfg

from .reorient_command import HoldReorientCommand


@configclass
class HoldReorientCommandCfg(ReorientCommandCfg):
    """Configuration for an orientation goal that must be held before it advances."""

    class_type: type = HoldReorientCommand

    hold_steps: int = MISSING
    """Consecutive control steps below the orientation threshold before the goal counts as reached."""

    dwell_steps: int = MISSING
    """Control steps the reached goal is kept before the next one is drawn."""
