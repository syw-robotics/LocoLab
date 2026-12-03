# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from isaaclab.utils import configclass

from locolab.tasks.manager_based.locomotion.velocity.mdp.actions import JointPositionActionCfg

from .ema_actions import EMAJointPositionAction


@configclass
class EMAJointPositionActionCfg(JointPositionActionCfg):
    """Configuration for the smoothed joint position action term."""

    class_type: type = EMAJointPositionAction

    alpha: float = 1.0
    """Weight of the new target in the moving average. 1.0 disables smoothing."""
