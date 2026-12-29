# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

import torch

from isaaclab.utils import configclass

from locolab.tasks.manager_based.locomotion.velocity.mdp.commands import FlatPatchVelocityCommandCfg
from locolab.tasks.manager_based.locomotion.velocity.mdp.commands.flat_patch_velocity_command import (
    FlatPatchVelocityCommand,
)
from locolab.utils.terrains.continuous_terrain import CONTINUOUS_EVAL_TERRAIN_CFG

from .rough_env_cfg import Go2RoughEnvCfg


class _RouteVelocityCommand(FlatPatchVelocityCommand):
    """Reuse the velocity controller with ordered targets from the evaluation map."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._waypoint_count = self._flat_patches.shape[2]
        self._waypoint = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        for index in range(self._waypoint_count):
            self.metrics[f"waypoint_{index + 1}"] = torch.zeros(self.num_envs, device=self.device)

    def _resample_command(self, env_ids):
        self._waypoint[env_ids] = 0
        self._sampled_standing[env_ids] = False
        self.target_pos_w[env_ids] = self._flat_patches[
            self._terrain.terrain_levels[env_ids], self._terrain.terrain_types[env_ids], 0
        ]

    def _update_command(self):
        distance = torch.linalg.vector_norm(self.target_pos_w[:, :2] - self.robot.data.root_pos_w.torch[:, :2], dim=1)
        reached = distance <= self.cfg.target_distance_threshold
        self._waypoint.add_(reached & (self._waypoint < self._waypoint_count))
        self._sampled_standing.copy_(self._waypoint == self._waypoint_count)
        self.target_pos_w[:] = self._flat_patches[
            self._terrain.terrain_levels, self._terrain.terrain_types, self._waypoint.clamp_max(self._waypoint_count - 1)
        ]
        for index, metric in enumerate(self.metrics.values()):
            metric.copy_(self._waypoint > index)
        super()._update_command()


@configclass
class Go2ContinuousEnvCfg_PLAY(Go2RoughEnvCfg):
    """Run the rough-terrain policy along three routes on a shared continuous map."""

    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 3
        self.scene.terrain.terrain_generator = CONTINUOUS_EVAL_TERRAIN_CFG.copy()
        self.episode_length_s = 35.0
        self.curriculum = None
        self.events.push_robot_by_setting_velocity = None
        self.events.reset_base.params["pose_range"]["yaw"] = (0.0, 0.0)
        self.terminations.terrain_out_of_bounds.params["out_of_bounds_distance"] = -0.75
        self.commands.base_velocity = FlatPatchVelocityCommandCfg(
            class_type=_RouteVelocityCommand,
            asset_name="robot",
            flat_patch_key="route",
            resampling_time_range=(60.0, 60.0),
            max_linear_velocity=0.8,
            target_distance_threshold=0.35,
        )
