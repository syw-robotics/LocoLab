# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

import locolab.tasks.manager_based.locomotion.velocity.mdp as mdp

from . import FOOT_LINK_NAMES, OTHER_BODY_LINK_NAMES, TORSO_LINK_NAME


@configclass
class EventCfg:
    """Configuration for events."""

    # ===== startup ===== (4 events)
    # 1.
    randomize_feet_material = EventTerm(
        func=mdp.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=FOOT_LINK_NAMES),
            "static_friction_range": (0.2, 1.2),
            "dynamic_friction_range": (0.2, 1.2),
            "restitution_range": (0.0, 0.3),
            "num_buckets": 64,
            "make_consistent": (
                True
            ),  # Ensure dynamic friction is less than or equal to static friction. This obeys the physics constraint on friction values.
        },
    )
    # 2.
    randomize_base_mass = EventTerm(
        func=mdp.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=TORSO_LINK_NAME),
            "mass_distribution_params": (-1.0, 3.0),
            "operation": "add",
            "recompute_inertia": True,
        },
    )
    # 3.
    randomize_other_bodies_mass = EventTerm(
        func=mdp.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=OTHER_BODY_LINK_NAMES),
            "mass_distribution_params": (0.95, 1.05),
            "operation": "scale",
            "recompute_inertia": True,
        },
    )
    # 4.
    randomize_base_com = EventTerm(
        func=mdp.randomize_rigid_body_com,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=TORSO_LINK_NAME),
            "com_range": {"x": (-0.025, 0.025), "y": (-0.05, 0.05), "z": (-0.05, 0.05)},
        },
    )
    # 5.
    randomize_joint_encoder_bias = EventTerm(
        func=mdp.randomize_encoder_bias,
        mode="startup",
        params={"asset_cfg": SceneEntityCfg("robot"), "bias_range": (-0.01, 0.01)},
    )

    # ===== reset ===== (2 events)
    # 1.
    reset_base = EventTerm(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5), "z": (0.00, 0.01), "yaw": (-3.14, 3.14)},
            "velocity_range": {
                "x": (0.0, 0.0),
                "y": (0.0, 0.0),
                "roll": (0.0, 0.0),
                "pitch": (0.0, 0.0),
                "yaw": (0.0, 0.0),
            },
        },
    )
    # 2.
    reset_robot_joints = EventTerm(
        func=mdp.reset_joints_by_offset,
        mode="reset",
        params={
            "position_range": (-0.10, 0.10),
            "velocity_range": (0.0, 0.0),
        },
    )

    # ===== interval ===== (1 events)
    # 1.
    push_robot_by_setting_velocity = EventTerm(
        func=mdp.push_by_setting_velocity,
        mode="interval",
        interval_range_s=(8.0, 12.0),
        params={
            "velocity_range": {"x": (-0.1, 0.1), "y": (-0.1, 0.1)},
            "debug_vis_cfg": mdp.PushDebugVisCfg(),
        },
    )
    #  push_robot_by_setting_velocity = EventTerm(
    #      func=mdp.push_body_by_velocity_impulse,
    #      mode="interval",
    #      interval_range_s=(10.0, 15.0),
    #      params={
    #          "asset_cfg": SceneEntityCfg("robot", body_names=[TORSO_LINK_NAME]),
    #          "velocity_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5)},
    #          "debug_vis_cfg": mdp.PushDebugVisCfg(),
    #      },
    #  )

@configclass
class FlatEventCfg(EventCfg):
    assistive_force = EventTerm(
        func=mdp.apply_assistive_force,
        mode="interval",
        interval_range_s=(1.0, 1.0),
        is_global_time=True,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=TORSO_LINK_NAME),
            "starting_force": 300.0,
            "decay_steps": 12_000,  # vanish after 500 iter: 500 * 24 = 12_000
        },
    )


@configclass
class RoughEventCfg(EventCfg):
    pass
