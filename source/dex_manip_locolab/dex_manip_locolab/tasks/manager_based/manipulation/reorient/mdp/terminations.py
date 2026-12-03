# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Termination of environments whose simulation broke down."""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from isaaclab.managers import SceneEntityCfg

if TYPE_CHECKING:
    from isaaclab.assets import Articulation, RigidObject
    from isaaclab.envs import ManagerBasedRLEnv


def non_finite_state(
    env: ManagerBasedRLEnv,
    robot_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Environments whose joint or object state is NaN or infinite, so that only they reset.

    It follows Isaac Lab's ``solver_fault``, which needs a newer Isaac Lab than the 3.0.0 release.
    """
    robot: Articulation = env.scene[robot_cfg.name]
    obj: RigidObject = env.scene[object_cfg.name]
    joints = torch.cat((robot.data.joint_pos.torch, robot.data.joint_vel.torch), dim=-1)
    pose = torch.cat((obj.data.root_pose_w.torch, obj.data.root_vel_w.torch), dim=-1)
    return ~(joints.isfinite().all(dim=-1) & pose.isfinite().all(dim=-1))
