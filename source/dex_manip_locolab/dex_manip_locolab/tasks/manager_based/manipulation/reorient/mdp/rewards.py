# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Reward terms for in-hand reorientation that the shared libraries do not provide."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import torch

from isaaclab.managers import ManagerTermBase, SceneEntityCfg
from isaaclab.utils.math import quat_error_magnitude

from .terminations import non_finite_state

if TYPE_CHECKING:
    from isaaclab.assets import Articulation, RigidObject
    from isaaclab.envs import ManagerBasedRLEnv
    from isaaclab.managers import RewardTermCfg

    from .commands import HoldReorientCommand


def track_orientation_linear(
    env: ManagerBasedRLEnv, command_name: str, object_cfg: SceneEntityCfg = SceneEntityCfg("object")
) -> torch.Tensor:
    """Reward a small orientation error: 1 inside the success threshold, then 1/pi less per radian beyond it."""
    obj: RigidObject = env.scene[object_cfg.name]
    command: HoldReorientCommand = env.command_manager.get_term(command_name)
    error = quat_error_magnitude(obj.data.root_quat_w.torch, command.quat_command_w)
    return 1.0 - ((error - command.cfg.orientation_success_threshold) / math.pi).clamp(0.0, 1.0)


def goal_dwell(env: ManagerBasedRLEnv, command_name: str) -> torch.Tensor:
    """Reward staying on a reached goal. Each step pays the number of steps already spent on it."""
    command: HoldReorientCommand = env.command_manager.get_term(command_name)
    return command.dwell_reward


def joint_effort_ratio_l2(env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")) -> torch.Tensor:
    """Penalize joint torques as fractions of their effort limits using L2 squared kernel."""
    asset: Articulation = env.scene[asset_cfg.name]
    ratio = asset.actuators.applied_effort.torch / asset.data.joint_effort_limits.torch
    return torch.sum(torch.square(ratio[:, asset_cfg.joint_ids]), dim=1)


class joint_target_smoothness_l2(ManagerTermBase):
    """Penalize the second finite difference of an action term's joint position targets.

    The targets are what the motors receive, so this measures the chatter that reaches the hardware
    after the action term's scaling and smoothing.
    """

    def __init__(self, cfg: RewardTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._term = env.action_manager.get_term(cfg.params["action_name"])
        # the two previous targets, newest first
        self._history = self._term.processed_actions.repeat(2, 1, 1)

    def reset(self, env_ids=None) -> None:
        """Start the history at the action term's reset targets, so that a new episode begins at rest."""
        if env_ids is None:
            env_ids = slice(None)
        self._history[:, env_ids] = self._term.processed_actions[env_ids]

    def __call__(self, env: ManagerBasedRLEnv, action_name: str) -> torch.Tensor:
        target = self._term.processed_actions
        penalty = torch.sum(torch.square(target - 2.0 * self._history[0] + self._history[1]), dim=1)
        self._history[1] = self._history[0]
        self._history[0] = target
        return penalty


def zero_reward_on_non_finite_state(env: ManagerBasedRLEnv) -> float:
    """Zero the rewards of environments whose state is not finite, before summation and episode accumulation.

    Configure it after every other reward term, with a nonzero weight. It follows Isaac Lab's
    ``zero_reward_on_solver_fault``, which needs a newer Isaac Lab than the 3.0.0 release.
    """
    env.reward_manager._step_reward.masked_fill_(non_finite_state(env)[:, None], 0.0)
    return 0.0
