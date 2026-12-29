# Copyright (c) 2026, The Loco Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from .... import mdp
from . import GO2W_LEG_JOINTS, GO2W_WHEEL_BODIES

LEG_ASSET = SceneEntityCfg("robot", joint_names=GO2W_LEG_JOINTS)
WHEEL_ASSET = SceneEntityCfg("robot", body_names=GO2W_WHEEL_BODIES, preserve_order=True)
WHEEL_SENSOR = SceneEntityCfg("contact_forces", body_names=GO2W_WHEEL_BODIES, preserve_order=True)


@configclass
class RewardsCfg:
    track_ang_vel_z_exp = RewTerm(
        func=mdp.track_ang_vel_z_exp,
        weight=1.6,
        params={"command_name": "base_velocity", "std": 0.70},
    )
    lin_vel_z_l2 = RewTerm(func=mdp.lin_vel_z_l2, weight=-1.0)
    ang_vel_xy_l2 = RewTerm(func=mdp.ang_vel_xy_l2, weight=-0.05)
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2, weight=-1.0)
    base_height_l2 = RewTerm(func=mdp.base_height_l2, weight=-1.0, params={"target_height": 0.40})

    joint_hip_deviation_l1 = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.05,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*_hip_joint"])},
    )
    joint_acc_l2 = RewTerm(func=mdp.joint_acc_l2, weight=-2.5e-7, params={"asset_cfg": LEG_ASSET})
    joint_torques_l2 = RewTerm(func=mdp.joint_torques_l2, weight=-1.0e-4, params={"asset_cfg": LEG_ASSET})
    joint_power_l1 = RewTerm(func=mdp.joint_power_l1, weight=-2.0e-5, params={"asset_cfg": LEG_ASSET})
    joint_pos_limits = RewTerm(func=mdp.joint_pos_limits, weight=-10.0, params={"asset_cfg": LEG_ASSET})
    stand_still = RewTerm(
        func=mdp.stand_still, weight=-1.0, params={"command_name": "base_velocity", "asset_cfg": LEG_ASSET}
    )
    action_rate_l2 = RewTerm(func=mdp.action_rate_l2, weight=-0.005)
    action_smoothness_l2 = RewTerm(func=mdp.action_smoothness_l2, weight=-0.003)

    track_planar_velocity = RewTerm(
        func=mdp.track_planar_velocity, weight=3.0, params={"command_name": "base_velocity", "scale": 0.40}
    )
    wheel_step = RewTerm(
        func=mdp.wheel_contact_pattern, weight=0.5, params={"command_name": "base_velocity", "sensor_cfg": WHEEL_SENSOR}
    )
    wheel_lateral_slip = RewTerm(
        func=mdp.wheel_lateral_slip, weight=-0.15, params={"sensor_cfg": WHEEL_SENSOR, "asset_cfg": WHEEL_ASSET}
    )
    flight = RewTerm(func=mdp.feet_flight, weight=-0.5, params={"sensor_cfg": WHEEL_SENSOR})


@configclass
class RoughRewardsCfg(RewardsCfg):
    base_height_l2 = RewTerm(
        func=mdp.base_height_l2,
        weight=-1.0,
        params={"target_height": 0.40, "sensor_cfg": SceneEntityCfg("height_scanner"), "center_scan_size": (0.3, 0.3)},
    )
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2, weight=-0.2)
