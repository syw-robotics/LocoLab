# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

GO2W_LEG_JOINTS = [
    f"{leg}_{joint}_joint" for leg in ("FR", "FL", "RR", "RL") for joint in ("hip", "thigh", "calf")
]
GO2W_WHEEL_JOINTS = ["FR_foot_joint", "FL_foot_joint", "RR_foot_joint", "RL_foot_joint"]
GO2W_WHEEL_BODIES = ["FR_foot", "FL_foot", "RR_foot", "RL_foot"]

# Older training configs reference these reward functions at this package path.
from ....mdp.rewards import track_planar_velocity, wheel_contact_pattern, wheel_lateral_slip
from .actions_cfg import ActionsCfg
from .commands_cfg import CommandsCfg
from .curriculumns_cfg import RoughCurriculumsCfg
from .events_cfg import EventsCfg
from .observations_cfg import PrivObsCfg, PropObsCfg, RoughPrivObsCfg
from .rewards_cfg import RewardsCfg, RoughRewardsCfg
from .terminations_cfg import FlatTerminationsCfg, RoughTerminationsCfg

__all__ = [
    "ActionsCfg",
    "CommandsCfg",
    "EventsCfg",
    "PrivObsCfg",
    "PropObsCfg",
    "RewardsCfg",
    "FlatTerminationsCfg",
    "RoughCurriculumsCfg",
    "RoughPrivObsCfg",
    "RoughRewardsCfg",
    "RoughTerminationsCfg",
    "track_planar_velocity",
    "wheel_contact_pattern",
    "wheel_lateral_slip",
]
