# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Implicit actuator group for the Wuji Hand 2.

Reference: https://github.com/wuji-technology/wuji-mjlab (gains identified for in-hand reorientation)
"""

from isaaclab.actuators import ImplicitActuatorCfg

# fmt: off
# joint: (stiffness [N m/rad], damping [N m s/rad], effort limit [N m]), in SDK order
HAND2_DRIVE = {
    "r_thumb_cmc_flex":         (1.354985, 0.047690, 1.02),
    "r_thumb_cmc_abd":          (2.198821, 0.062838, 0.83),
    "r_thumb_mcp":              (0.886467, 0.027982, 0.35),
    "r_thumb_ip":               (0.654026, 0.020457, 0.21),
    "r_index_finger_mcp_flex":  (1.345207, 0.047402, 1.05),
    "r_index_finger_mcp_abd":   (0.889460, 0.027239, 0.38),
    "r_index_finger_pip":       (0.779361, 0.024489, 0.31),
    "r_index_finger_dip":       (0.656424, 0.020508, 0.30),
    "r_middle_finger_mcp_flex": (1.299313, 0.045699, 1.06),
    "r_middle_finger_mcp_abd":  (0.942641, 0.027846, 0.39),
    "r_middle_finger_pip":      (0.737250, 0.023408, 0.32),
    "r_middle_finger_dip":      (0.710314, 0.022366, 0.29),
    "r_ring_finger_mcp_flex":   (1.276892, 0.046209, 1.02),
    "r_ring_finger_mcp_abd":    (1.013334, 0.028704, 0.41),
    "r_ring_finger_pip":        (0.859159, 0.027436, 0.28),
    "r_ring_finger_dip":        (0.648064, 0.020448, 0.30),
    "r_pinky_mcp_flex":         (1.102915, 0.043816, 0.87),
    "r_pinky_mcp_abd":          (0.910201, 0.026593, 0.36),
    "r_pinky_pip":              (0.861968, 0.027476, 0.28),
    "r_pinky_dip":              (0.656704, 0.020611, 0.30),
}
# fmt: on

hand2_actuators = {
    "fingers": ImplicitActuatorCfg(
        joint_names_expr=list(HAND2_DRIVE),
        stiffness={name: drive[0] for name, drive in HAND2_DRIVE.items()},
        damping={name: drive[1] for name, drive in HAND2_DRIVE.items()},
        joint_effort_limit={name: drive[2] for name, drive in HAND2_DRIVE.items()},
    ),
}
