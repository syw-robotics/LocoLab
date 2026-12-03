# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Observations of the object and its goal in the frame of the hand's root.

The root is the mount the hand is bolted to. A camera tracking the object reports its pose
relative to a tag on that mount, so these terms are what a real setup can measure.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from isaaclab.managers import SceneEntityCfg
from isaaclab.utils.math import matrix_from_quat, quat_apply_inverse, quat_inv, quat_mul

if TYPE_CHECKING:
    from isaaclab.assets import Articulation, RigidObject
    from isaaclab.envs import ManagerBasedRLEnv

    from .commands import HoldReorientCommand


def object_pos_b(
    env: ManagerBasedRLEnv,
    robot_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Object position in the robot's root frame [m]."""
    robot: Articulation = env.scene[robot_cfg.name]
    obj: RigidObject = env.scene[object_cfg.name]
    return quat_apply_inverse(robot.data.root_quat_w.torch, obj.data.root_pos_w.torch - robot.data.root_pos_w.torch)


def goal_rot_error_6d_b(
    env: ManagerBasedRLEnv,
    command_name: str,
    robot_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Rotation taking the goal to the object, in the robot's root frame.

    Returned as the first two columns of the rotation matrix, flattened row by row.
    It equals ``(1, 0, 0, 1, 0, 0)`` when the object is at the goal.
    """
    robot: Articulation = env.scene[robot_cfg.name]
    obj: RigidObject = env.scene[object_cfg.name]
    command: HoldReorientCommand = env.command_manager.get_term(command_name)
    root_quat_inv = quat_inv(robot.data.root_quat_w.torch)
    object_quat_b = quat_mul(root_quat_inv, obj.data.root_quat_w.torch)
    goal_quat_b = quat_mul(root_quat_inv, command.quat_command_w)
    return matrix_from_quat(quat_mul(object_quat_b, quat_inv(goal_quat_b)))[..., :2].flatten(start_dim=1)


def joint_pos_target_error(
    env: ManagerBasedRLEnv, action_name: str = "joint_pos", asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Encoder joint position minus the commanded target [rad].

    The low-gain joints cannot reach their targets under load, so this error tells the policy
    how hard each joint is pushing. ``asset_cfg`` must list the action term's joints in its order.
    """
    asset: Articulation = env.scene[asset_cfg.name]
    joint_ids = asset_cfg.joint_ids
    encoder_pos = asset.data.joint_pos.torch[:, joint_ids] + asset.encoder_bias[:, joint_ids]
    return encoder_pos - env.action_manager.get_term(action_name).processed_actions


def goal_progress(env: ManagerBasedRLEnv, command_name: str) -> torch.Tensor:
    """Fractions of the hold and dwell phases completed for the current goal."""
    command: HoldReorientCommand = env.command_manager.get_term(command_name)
    return torch.stack(
        (command.hold_counter / command.cfg.hold_steps, command.dwell_counter / command.cfg.dwell_steps), dim=-1
    )
