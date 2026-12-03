# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Joint position action smoothed for a real hand."""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

from locolab.tasks.manager_based.locomotion.velocity.mdp.actions.delayed_actions import (
    EncoderBiasJointPositionAction,
)

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv

    from .actions_cfg import EMAJointPositionActionCfg


class EMAJointPositionAction(EncoderBiasJointPositionAction):
    """Low-pass the position target and keep it inside the soft joint limits.

    The target starts at the default joint position on every reset.
    """

    cfg: EMAJointPositionActionCfg

    def __init__(self, cfg: EMAJointPositionActionCfg, env: ManagerBasedEnv):
        super().__init__(cfg, env)
        self._default = self._asset.data.default_joint_pos.torch[:, self._joint_ids].clone()
        self._limits = self._asset.data.soft_joint_pos_limits.torch[:, self._joint_ids]
        self._processed_actions[:] = self._default

    def process_actions(self, actions: torch.Tensor):
        # Newer Isaac Lab writes the processed actions in place, and a recorded apply_actions reads that
        # buffer, so keep a copy of the previous target and write the result back into the same buffer.
        previous = self._processed_actions.clone()
        super().process_actions(actions)
        target = self._processed_actions.clamp(self._limits[..., 0], self._limits[..., 1])
        self._processed_actions[:] = torch.lerp(previous, target, self.cfg.alpha)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        super().reset(env_ids)
        if env_ids is None:
            env_ids = slice(None)
        self._processed_actions[env_ids] = self._default[env_ids]
