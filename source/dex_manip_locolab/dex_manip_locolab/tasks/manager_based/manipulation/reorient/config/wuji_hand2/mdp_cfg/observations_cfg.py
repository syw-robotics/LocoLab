# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass
from isaaclab.utils.noise import GaussianNoiseCfg as Gnoise
from isaaclab.utils.noise import UniformNoiseCfg as Unoise

import dex_manip_locolab.tasks.manager_based.manipulation.reorient.mdp as mdp

from . import COMMAND_NAME, JOINT_NAMES, PRESERVE_ORDER

#
# We apply empirical normalization in z_rl for obs auto-scaling.
#


@configclass
class PolicyCfg(ObsGroup):
    """Observations the real hand can measure: joint encoders and the camera-tracked object pose."""

    # observation terms (order preserved)
    joint_pos = ObsTerm(
        func=mdp.joint_pos_rel_biased,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=JOINT_NAMES, preserve_order=PRESERVE_ORDER)},
        noise=Unoise(n_min=-0.05, n_max=0.05),
    )
    joint_pos_target_error = ObsTerm(
        func=mdp.joint_pos_target_error,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=JOINT_NAMES, preserve_order=PRESERVE_ORDER)},
    )
    object_pos = ObsTerm(func=mdp.object_pos_b, noise=Unoise(n_min=-0.008, n_max=0.008))
    goal_rot_error = ObsTerm(
        func=mdp.goal_rot_error_6d_b, params={"command_name": COMMAND_NAME}, noise=Gnoise(std=0.05)
    )
    actions = ObsTerm(func=mdp.last_action)

    def __post_init__(self):
        self.enable_corruption = True
        self.concatenate_terms = True


@configclass
class PrivilegedCfg(ObsGroup):
    """Noise-free observations with the velocities and goal progress only the simulator knows."""

    # observation terms (order preserved)
    joint_pos = ObsTerm(
        func=mdp.joint_pos_rel,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=JOINT_NAMES, preserve_order=PRESERVE_ORDER)},
    )
    joint_vel = ObsTerm(
        func=mdp.joint_vel_rel,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=JOINT_NAMES, preserve_order=PRESERVE_ORDER)},
    )
    joint_pos_target_error = ObsTerm(
        func=mdp.joint_pos_target_error,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=JOINT_NAMES, preserve_order=PRESERVE_ORDER)},
    )
    object_pos = ObsTerm(func=mdp.object_pos_b)
    object_lin_vel = ObsTerm(func=mdp.root_lin_vel_w, params={"asset_cfg": SceneEntityCfg("object")})
    object_ang_vel = ObsTerm(func=mdp.root_ang_vel_w, params={"asset_cfg": SceneEntityCfg("object")})
    goal_rot_error = ObsTerm(func=mdp.goal_rot_error_6d_b, params={"command_name": COMMAND_NAME})
    goal_progress = ObsTerm(func=mdp.goal_progress, params={"command_name": COMMAND_NAME})
    actions = ObsTerm(func=mdp.last_action)

    def __post_init__(self):
        self.enable_corruption = False
        self.concatenate_terms = True
