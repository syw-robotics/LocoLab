# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab.utils import configclass

from .... import mdp
from ....mdp import symmetry
from . import GO2W_LEG_JOINTS, GO2W_WHEEL_JOINTS


@configclass
class ActionsCfg:
    joint_pos = mdp.DelayedActionCfg(
        action=mdp.JointPositionActionCfg(
            asset_name="robot",
            joint_names=GO2W_LEG_JOINTS,
            scale={".*_hip_joint": 0.125, "^(?!.*_hip_joint).*": 0.25},
            use_default_offset=True,
            preserve_order=True,
            symmetry_transform=symmetry.joint_action,
        ),
        delay_range=(0, 1),
    )
    wheel_vel = mdp.DelayedActionCfg(
        action=mdp.JointVelocityActionCfg(
            asset_name="robot",
            joint_names=GO2W_WHEEL_JOINTS,
            preserve_order=True,
            scale=8.0,
            symmetry_transform=symmetry.joint_action,
        ),
        delay_range=(0, 1),
    )
