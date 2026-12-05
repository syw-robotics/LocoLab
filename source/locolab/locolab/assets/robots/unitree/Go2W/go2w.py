# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

"""Articulation for the Unitree Go2W with position-controlled legs and velocity-controlled wheels."""

from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

from locolab.assets.robots.common import LocoLabArticulationCfg, assetx_export_usd_cfg
from locolab.assets.robots.store import robot_directory
from locolab.utils.symmetry import complete_symmetry_mapping

GO2W_JOINT_SYMMETRY_MAPPING = complete_symmetry_mapping(
    {
        # leg joints
        "FR_hip_joint": (-1.0, "FL_hip_joint"),
        "RR_hip_joint": (-1.0, "RL_hip_joint"),
        "FR_thigh_joint": (1.0, "FL_thigh_joint"),
        "RR_thigh_joint": (1.0, "RL_thigh_joint"),
        "FR_calf_joint": (1.0, "FL_calf_joint"),
        "RR_calf_joint": (1.0, "RL_calf_joint"),
        # wheel joints
        "FR_foot_joint": (1.0, "FL_foot_joint"),
        "RR_foot_joint": (1.0, "RL_foot_joint"),
    }
)

GO2W_SPATIAL_SYMMETRY_MAPPING = complete_symmetry_mapping(
    {
        "FR_hip": "FL_hip",
        "RR_hip": "RL_hip",
        "FR_thigh": "FL_thigh",
        "RR_thigh": "RL_thigh",
        "FR_calf": "FL_calf",
        "RR_calf": "RL_calf",
        "FR_foot": "FL_foot",
        "RR_foot": "RL_foot",
        "base": "base",
    }
)

UNITREE_GO2W_CFG = LocoLabArticulationCfg(
    spawn=assetx_export_usd_cfg(
        asset_path=str(robot_directory("go2w") / "urdf" / "go2w_description.urdf"),
        foot_expression="/.*_foot/collisions.*",
        merge_fixed_joints=True,
        replace_cylinders_with_capsules=False,
        honor_dont_collapse=False,
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.43),
        joint_pos={".*_hip_joint": 0.0, ".*_thigh_joint": 0.8, ".*_calf_joint": -1.5, ".*_foot_joint": 0.0},
        joint_vel={".*": 0.0},
    ),
    actuators={
        "hips_thighs": ImplicitActuatorCfg(
            joint_names_expr=[".*_(hip|thigh)_joint"],
            joint_effort_limit=23.7,
            joint_velocity_limit=30.1,
            stiffness=25.0,
            damping=0.5,
        ),
        "calves": ImplicitActuatorCfg(
            joint_names_expr=[".*_calf_joint"],
            joint_effort_limit=35.55,
            joint_velocity_limit=20.07,
            stiffness=25.0,
            damping=0.5,
        ),
        "wheels": ImplicitActuatorCfg(
            joint_names_expr=[".*_foot_joint"],
            joint_effort_limit=23.7,
            joint_velocity_limit=30.1,
            stiffness=0.0,
            damping=0.5,
        ),
    },
    joint_symmetry_mapping=GO2W_JOINT_SYMMETRY_MAPPING,
    spatial_symmetry_mapping=GO2W_SPATIAL_SYMMETRY_MAPPING,
)
