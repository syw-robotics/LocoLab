# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Curriculum of the object pushes, after wuji-mjlab's disturbance curriculum."""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

from isaaclab.managers import CurriculumTermCfg, ManagerTermBase

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


class push_speed_levels(ManagerTermBase):
    """Raise the top speed of a push event with training progress and episode survival.

    The top speed rises from the lowest one to ``max_speed`` while the step counter goes through ``ramp_steps``,
    scaled by a survival level in [``min_level``, 1]. Every episode that lasts ``target_steps`` raises the level
    by ``increase``; every earlier termination lowers it by ``decrease`` times the fraction of ``target_steps``
    it missed. Both are divided by the number of environments.
    """

    def __init__(self, cfg: CurriculumTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._level = cfg.params["min_level"]

    def __call__(
        self,
        env: ManagerBasedRLEnv,
        env_ids: Sequence[int],
        event_term_name: str,
        max_speed: float,
        ramp_steps: tuple[int, int],
        target_steps: int,
        increase: float,
        decrease: float,
        min_level: float,
    ) -> dict[str, float]:
        steps = env.episode_length_buf[env_ids].float()
        lasted = steps >= target_steps
        dropped = env.termination_manager.terminated[env_ids] & ~lasted
        change = increase * lasted.sum() - decrease * ((1.0 - steps / target_steps) * dropped).sum()
        self._level = min(max(self._level + change.item() / env.num_envs, min_level), 1.0)
        progress = min(max((env.common_step_counter - ramp_steps[0]) / (ramp_steps[1] - ramp_steps[0]), 0.0), 1.0)
        params = env.event_manager.get_term_cfg(event_term_name).params
        lowest = params["speed_range"][0]
        params["speed_range"] = (lowest, lowest + (max_speed - lowest) * progress * self._level)
        return {"top_speed": params["speed_range"][1], "level": self._level}
