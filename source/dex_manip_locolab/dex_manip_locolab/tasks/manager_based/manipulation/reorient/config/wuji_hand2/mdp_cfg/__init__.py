# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

COMMAND_NAME = "object_pose"

PRESERVE_ORDER = True

# ===== joints =====
# fmt: off
JOINT_NAMES = [
    "r_thumb_cmc_flex", "r_thumb_cmc_abd", "r_thumb_mcp", "r_thumb_ip",
    "r_index_finger_mcp_flex", "r_index_finger_mcp_abd", "r_index_finger_pip", "r_index_finger_dip",
    "r_middle_finger_mcp_flex", "r_middle_finger_mcp_abd", "r_middle_finger_pip", "r_middle_finger_dip",
    "r_ring_finger_mcp_flex", "r_ring_finger_mcp_abd", "r_ring_finger_pip", "r_ring_finger_dip",
    "r_pinky_mcp_flex", "r_pinky_mcp_abd", "r_pinky_pip", "r_pinky_dip",
]
# fmt: on
# Every joint except the abduction joint of each finger.
FLEXION_JOINT_NAMES = ["r_.*(?<!_abd)$"]

# ===== links =====
# The five digits, thumb to pinky.
DIGITS = ("thumb", "index_finger", "middle_finger", "ring_finger", "pinky")
# The links of a digit that have colliders; its first link lies inside the palm's.
_COLLIDER_LINKS = "(proximal_abd|middle|distal|tip_sensor_frame)"
# The proximal and middle phalanges, whose colliders are capsules.
CAPSULE_LINK_NAMES = [".*_proximal_abd", ".*_middle"]
# Links with colliders, in two groups with their own contact parameters: the palm with the thumb, the other fingers.
PALM_THUMB_LINK_NAMES = ["r_wrist", f"r_thumb_{_COLLIDER_LINKS}"]
FINGER_LINK_NAMES = [f"r_({'|'.join(DIGITS[1:])})_{_COLLIDER_LINKS}"]

from .actions_cfg import ActionsCfg
from .commands_cfg import CommandsCfg
from .curriculumns_cfg import CurriculumsCfg
from .events_cfg import EventCfg
from .observations_cfg import PolicyCfg, PrivilegedCfg
from .rewards_cfg import RewardsCfg
from .terminations_cfg import TerminationsCfg

__all__ = [
    "ActionsCfg",
    "CommandsCfg",
    "CurriculumsCfg",
    "EventCfg",
    "PolicyCfg",
    "PrivilegedCfg",
    "RewardsCfg",
    "TerminationsCfg",
]
