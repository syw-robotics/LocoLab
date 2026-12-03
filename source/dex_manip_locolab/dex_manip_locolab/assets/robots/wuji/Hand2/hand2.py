# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Configuration for the Wuji Hand 2 right hand.

Reference: https://github.com/wuji-technology/wuji-description
"""

import os

from isaaclab.assets.articulation import ArticulationCfg
from isaaclab.sim.schemas import UsdPhysicsRigidBodyCfg
from isaaclab.sim.spawners.materials import UsdPhysicsRigidBodyMaterialCfg

from isaaclab_newton.sim.schemas import MujocoCollisionCfg, NewtonArticulationCfg
from isaaclab_newton.sim.spawners.materials import NewtonMaterialCfg

from dex_manip_locolab.assets.robots.wuji.Hand2.hand2_actuators import HAND2_DRIVE, hand2_actuators
from locolab.assets.robots.common import LocoLabArticulationCfg, assetx_export_usd_cfg

_HAND2_DIR = os.path.dirname(os.path.abspath(__file__))
_HAND2_RIGHT_REORIENT_XML = os.path.join(_HAND2_DIR, "xml", "right_reorient.xml")

# Thumb to pinky, four joints each: the wuji_sdk joint order.
HAND2_JOINT_SDK_NAMES = list(HAND2_DRIVE)

# The collision_props of the hand config replace what the helper derives from foot_expression.
_HAND2_RIGHT_SPAWN = assetx_export_usd_cfg(
    asset_path=_HAND2_RIGHT_REORIENT_XML, foot_expression="/.*/collisions.*", merge_fixed_joints=False
)

WUJI_HAND2_RIGHT_CFG = LocoLabArticulationCfg(
    # the wuji_sdk device name of the hand
    deployment_robot="wuji_hand_2",
    spawn=_HAND2_RIGHT_SPAWN.replace(
        articulation_props=[NewtonArticulationCfg(self_collision_enabled=True)],
        # The kinematic mount becomes a mocap body in Newton's MuJoCo solver, so a reset can tilt the hand,
        # as it does on wuji-mjlab's mocap base.
        rigid_props={
            "/.*": [_HAND2_RIGHT_SPAWN.rigid_props],
            "/r_mount": [UsdPhysicsRigidBodyCfg(kinematic_enabled=True)],
        },
        # The contact model of wuji-mjlab's reorient task. Any link may touch the object, so every collider has
        # tangential friction. Its priority over the object (0 by default) makes MuJoCo take condim, friction,
        # solref and solimp of each hand-object contact from the hand alone.
        collision_props={
            "/.*/collisions.*": [
                MujocoCollisionCfg(condim=3, priority=1, solref=(0.02, 1.5), solimp=(0.9, 0.95, 0.001, 0.5, 2.0))
            ]
        },
        physics_material=[
            UsdPhysicsRigidBodyMaterialCfg(static_friction=0.7, dynamic_friction=0.7, restitution=0.0),
            NewtonMaterialCfg(torsional_friction=0.005, rolling_friction=0.0001),
        ],
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        # Palm up: the mount's x, y, z axes point along world y, z, x.
        pos=(0.0, 0.0, 0.5),
        rot=(0.5, 0.5, 0.5, 0.5),
        # Cage grasp around an object resting on the palm.
        joint_pos={
            "r_thumb_cmc_flex": 0.8,
            "r_thumb_cmc_abd": -0.3,
            "r_thumb_mcp": 0.5,
            "r_thumb_ip": 0.4,
            "r_(index|middle)_finger_mcp_flex": 0.45,
            "r_index_finger_mcp_abd": -0.15,
            "r_index_finger_pip": 0.8,
            "r_index_finger_dip": 0.5,
            "r_middle_finger_mcp_abd": 0.0,
            "r_middle_finger_pip": 0.9,
            "r_middle_finger_dip": 0.3,
            "r_ring_finger_mcp_flex": 0.6,
            "r_ring_finger_mcp_abd": 0.15,
            "r_ring_finger_pip": 1.1,
            "r_ring_finger_dip": 0.2,
            "r_pinky_mcp_flex": 1.2,
            "r_pinky_mcp_abd": 0.2,
            "r_pinky_pip": 0.8,
            "r_pinky_dip": 0.4,
        },
        joint_vel={".*": 0.0},
    ),
    actuators=hand2_actuators,
    joint_sdk_names=HAND2_JOINT_SDK_NAMES,
)
"""Configuration for the Wuji Hand 2 right hand, fixed at its mount, with the reorientation collision overlay."""
