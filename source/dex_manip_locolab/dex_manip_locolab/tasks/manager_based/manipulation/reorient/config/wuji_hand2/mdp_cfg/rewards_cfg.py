# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

import dex_manip_locolab.tasks.manager_based.manipulation.reorient.mdp as mdp

from . import COMMAND_NAME, JOINT_NAMES


@configclass
class RewardsCfg:
    """Reward terms for the MDP."""

    # ===== task-specific rewards =====
    track_orientation = RewTerm(func=mdp.track_orientation_linear, weight=15.0, params={"command_name": COMMAND_NAME})
    goal_dwell = RewTerm(func=mdp.goal_dwell, weight=4.694, params={"command_name": COMMAND_NAME})

    # ===== penalty rewards =====
    # -- object --
    # The reward manager scales by the 0.02 s step, so one drop costs 500.
    object_dropped = RewTerm(func=mdp.is_terminated_term, weight=-25000.0, params={"term_keys": "object_out_of_reach"})
    # -- joint --
    joint_deviation_l2 = RewTerm(
        func=mdp.joint_deviation_l2, weight=-0.2, params={"asset_cfg": SceneEntityCfg("robot", joint_names=JOINT_NAMES)}
    )
    joint_effort_ratio_l2 = RewTerm(
        func=mdp.joint_effort_ratio_l2,
        weight=-24.0,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=JOINT_NAMES)},
    )
    # -- action --
    joint_target_smoothness_l2 = RewTerm(
        func=mdp.joint_target_smoothness_l2, weight=-30.0, params={"action_name": "joint_pos"}
    )

    # ===== keep last =====
    # an environment whose simulation broke down earns nothing on the step that terminates it
    non_finite_state = RewTerm(func=mdp.zero_reward_on_non_finite_state, weight=1.0)
