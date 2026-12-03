# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Orientation goal that has to be held before the next one is drawn."""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

from isaaclab_tasks.core.reorient.mdp import ReorientCommand

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv

    from .commands_cfg import HoldReorientCommandCfg


class HoldReorientCommand(ReorientCommand):
    """Uniform SO(3) orientation goals that advance through a hold and a dwell phase.

    A goal is reached once the orientation error has stayed below the threshold for ``hold_steps``
    consecutive control steps. The command then keeps the goal for ``dwell_steps`` steps before
    drawing the next one, so that the policy learns to settle on a goal instead of passing through it.
    """

    cfg: HoldReorientCommandCfg

    def __init__(self, cfg: HoldReorientCommandCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        # consecutive on-goal steps while approaching, and steps since the goal was reached
        self.hold_counter = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self.dwell_counter = torch.zeros_like(self.hold_counter)
        # on-goal steps of the current dwell, paid out as the dwell reward while on the goal
        self.dwell_on_goal = torch.zeros_like(self.hold_counter)
        self.dwell_reward = torch.zeros(self.num_envs, device=self.device)
        self.metrics["goals_reached"] = torch.zeros(self.num_envs, device=self.device)

    def _resample_command(self, env_ids: Sequence[int]):
        super()._resample_command(env_ids)
        self.hold_counter[env_ids] = 0
        self.dwell_counter[env_ids] = 0
        self.dwell_on_goal[env_ids] = 0
        self.dwell_reward[env_ids] = 0.0

    def _update_command(self):
        on_goal = self.metrics["orientation_error"] < self.cfg.orientation_success_threshold
        dwelling = self.dwell_counter > 0

        self.hold_counter = torch.where(on_goal & ~dwelling, self.hold_counter + 1, 0)
        reached = self.hold_counter >= self.cfg.hold_steps
        self.metrics["goals_reached"] += reached

        self.dwell_on_goal += dwelling & on_goal
        self.dwell_reward = (dwelling & on_goal) * self.dwell_on_goal.float()
        self.dwell_counter += dwelling | reached
        self._resample((self.dwell_counter >= self.cfg.dwell_steps).nonzero(as_tuple=False).squeeze(-1))
