# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

import dex_manip_locolab.tasks.manager_based.manipulation.reorient.mdp as mdp

from . import CAPSULE_LINK_NAMES, FINGER_LINK_NAMES, FLEXION_JOINT_NAMES, JOINT_NAMES, PALM_THUMB_LINK_NAMES

# Mounting pitch of the hand about world y [rad]: negative lowers the fingertips.
HAND_PITCH_RANGE = (-0.4, 0.1)
# Speed range of the object pushes [m/s]; the curriculum raises the upper bound.
PUSH_SPEED_RANGE = (0.05, 0.05)


@configclass
class EventCfg:
    """Configuration for events."""

    # ===== startup ===== (12 events)
    # 1.
    randomize_hand_material = EventTerm(
        func=mdp.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "static_friction_range": (0.49, 0.91),
            "dynamic_friction_range": (0.49, 0.91),
            "restitution_range": (0.0, 0.0),
            "num_buckets": 64,
            "make_consistent": True,
        },
    )
    # 2.
    randomize_hand_mass = EventTerm(
        func=mdp.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "mass_distribution_params": (0.4, 1.5),
            "operation": "scale",
            "recompute_inertia": False,
        },
    )
    # 3.
    randomize_hand_inertia = EventTerm(
        func=mdp.randomize_rigid_body_inertia,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "inertia_distribution_params": (0.4, 1.5),
            "operation": "scale",
        },
    )
    # 4.
    randomize_object_mass = EventTerm(
        func=mdp.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("object"),
            "mass_distribution_params": (0.4, 1.6),
            "operation": "scale",
            "recompute_inertia": True,
        },
    )
    # 5.
    randomize_object_com = EventTerm(
        func=mdp.randomize_rigid_body_com,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("object"),
            "com_range": {"x": (-0.003, 0.003), "y": (-0.003, 0.003), "z": (-0.003, 0.003)},
        },
    )
    # 6.
    randomize_actuator_gains = EventTerm(
        func=mdp.randomize_actuator_gains,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=JOINT_NAMES),
            "stiffness_distribution_params": (0.75, 1.5),
            "damping_distribution_params": (0.5, 2.0),
            "operation": "scale",
            "distribution": "log_uniform",
        },
    )
    # 7.
    randomize_joint_parameters = EventTerm(
        func=mdp.randomize_joint_parameters,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=JOINT_NAMES),
            "armature_distribution_params": (0.75, 1.3),
            "operation": "scale",
            "distribution": "uniform",
        },
    )
    # 8.
    randomize_joint_encoder_bias = EventTerm(
        func=mdp.randomize_encoder_bias,
        mode="startup",
        params={"asset_cfg": SceneEntityCfg("robot"), "bias_range": (-0.01, 0.01)},
    )
    # 9.
    randomize_finger_collider_scale = EventTerm(
        func=mdp.randomize_collider_scale,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=CAPSULE_LINK_NAMES),
            "scale_range": (0.97, 1.03),
        },
    )
    # 10.
    randomize_object_collider_scale = EventTerm(
        func=mdp.randomize_collider_scale,
        mode="startup",
        params={"asset_cfg": SceneEntityCfg("object"), "scale_range": (0.85, 1.15)},
    )
    # 11. The hand's colliders have the higher contact priority, so their parameters govern each contact.
    randomize_palm_thumb_contact = EventTerm(
        func=mdp.randomize_contact_solver_params,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=PALM_THUMB_LINK_NAMES),
            "time_constant_range": (1.0, 2.0),
            "damping_ratio_range": (0.8, 1.2),
            "width_range": (2.0, 5.0),
            "dmin_range": (0.5, 1.0),
        },
    )
    # 12.
    randomize_finger_contact = EventTerm(
        func=mdp.randomize_contact_solver_params,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=FINGER_LINK_NAMES),
            "time_constant_range": (1.0, 2.0),
            "damping_ratio_range": (0.8, 1.2),
            "width_range": (1.0, 2.0),
            "dmin_range": (0.5, 1.0),
        },
    )

    # ===== reset ===== (4 events)
    # 1. The pivot lies on the mount, at wuji-mjlab's pivot in its palm frame.
    reset_hand_pitch = EventTerm(
        func=mdp.reset_root_pose_about_world_axes,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot"),
            "pose_range": {"pitch": HAND_PITCH_RANGE},
            "pivot_in_root": (0.0, -0.00025, 0.0),
        },
    )
    # 2.
    reset_joints = EventTerm(
        func=mdp.reset_joints_by_offset,
        mode="reset",
        params={"position_range": (0.0, 0.0), "velocity_range": (0.0, 0.0)},
    )
    # 3. Open the fingers so that the object drops into the cage grasp.
    open_fingers = EventTerm(
        func=mdp.reset_joints_by_offset,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=FLEXION_JOINT_NAMES),
            "position_range": (-0.3, -0.1),
            "velocity_range": (0.0, 0.0),
        },
    )
    # 4.
    reset_object = EventTerm(
        func=mdp.reset_root_state_with_random_orientation,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("object"),
            "pose_range": {"x": (-0.01, 0.01), "y": (-0.01, 0.01), "z": (-0.01, 0.01)},
            "velocity_range": {},
        },
    )

    # ===== interval ===== (1 events)
    # 1. Not in the first 3 s of an episode.
    push_object_by_setting_speed = EventTerm(
        func=mdp.push_by_setting_speed,
        mode="interval",
        interval_range_s=(0.6, 1.8),
        params={"asset_cfg": SceneEntityCfg("object"), "speed_range": PUSH_SPEED_RANGE, "warmup_s": 3.0},
    )
