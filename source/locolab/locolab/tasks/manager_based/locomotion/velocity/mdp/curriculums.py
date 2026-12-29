# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Common functions that can be used to create curriculum for the learning environment.

The functions can be passed to the :class:`isaaclab.managers.CurriculumTermCfg` object to enable
the curriculum introduced by the function.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

from isaaclab.assets import Articulation
from isaaclab.managers import CurriculumTermCfg, ManagerTermBase, SceneEntityCfg

from locolab.utils.curriculum import resume_fields
from locolab.utils.terrains import TerrainImporter

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def _terrain_episode_distances(
    env: ManagerBasedRLEnv, env_ids: Sequence[int] | torch.Tensor | slice, asset_cfg: SceneEntityCfg
) -> tuple[torch.Tensor, torch.Tensor]:
    asset: Articulation = env.scene[asset_cfg.name]
    command = env.command_manager.get_command("base_velocity")
    distance = torch.norm(asset.data.root_pos_w.torch[env_ids, :2] - env.scene.env_origins[env_ids, :2], dim=1)
    commanded_distance = torch.norm(command[env_ids, :2], dim=1) * env.max_episode_length_s
    return distance, commanded_distance


def terrain_levels(
    env: ManagerBasedRLEnv,
    env_ids: Sequence[int],
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    log_by_terrain_type: bool = False,
) -> torch.Tensor:
    """Curriculum based on the distance the robot walked when commanded to move at a desired velocity.

    This term is used to increase the difficulty of the terrain when the robot walks far enough and decrease the
    difficulty when the robot walks less than half of the distance required by the commanded velocity.

    .. note::
        It is only possible to use this term with the terrain type ``generator``. For further information
        on different terrain types, check the :class:`isaaclab.terrains.TerrainImporter` class.

    Returns:
        The mean terrain level for the given environment ids.
    """
    terrain: TerrainImporter = env.scene.terrain
    distance, commanded_distance = _terrain_episode_distances(env, env_ids, asset_cfg)
    # robots that walked far enough progress to harder terrains
    move_up = distance > terrain.cfg.terrain_generator.size[0] / 2
    # robots that walked less than half of their required distance go to simpler terrains
    move_down = distance < commanded_distance * 0.5
    move_down *= ~move_up
    # update terrain levels
    terrain.update_env_origins(env_ids, move_up, move_down)
    levels = terrain.terrain_levels.float()
    if not log_by_terrain_type:
        return levels.mean()

    indices = getattr(terrain, "env_terrain_indices", None)
    if indices is None:
        raise ValueError(
            "TerrainImporter does not have `env_terrain_indices` variable. This curriculum function requires"
            " terrain type 'generator' with use_terrain_origins=True."
        )
    # Transfer all log values together instead of synchronizing the GPU per terrain type.
    names = tuple(terrain.cfg.terrain_generator.sub_terrains)
    counts = levels.new_zeros(len(names)).index_add_(0, indices, torch.ones_like(levels))
    sums = levels.new_zeros(len(names)).index_add_(0, indices, levels)
    overall, *values = torch.cat((levels.mean().view(1), sums / counts)).tolist()
    logs = {"all": overall}
    for name, value in zip(names, values):
        if math.isnan(value):
            raise ValueError(f'No environments of terrain "{name}" found.')
        logs[name] = value
    return logs


class terrain_levels_patr(ManagerTermBase):
    """Reallocate robots at episode reset using ViSiR-Parkour PATR (arXiv:2611.39105).

    Each environment keeps its initial terrain column as its primary assignment.
    Only episodes on that type change its saved level. The log ``home/<type>`` averages
    these levels across all environments with that primary type, even while reassigned.

    A primary score of at least ``s_cut`` allows temporary reassignment to a weaker type
    with probability at most ``1 - alpha``. Promote above ``d_up`` (default half a tile)
    and demote below ``rho_down`` times the commanded distance if promotion failed.
    """

    def __init__(self, cfg: CurriculumTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._terrain: TerrainImporter = env.scene.terrain
        generator = self._terrain.cfg.terrain_generator
        tile_types = self._terrain.terrain_origin_indices
        if generator is None or not generator.curriculum or tile_types is None:
            raise ValueError("PATR requires a curriculum terrain generator with terrain origins enabled.")

        # Rows are difficulty levels. Columns are terrain instances grouped by type.
        type_ids, self._type_by_column, self._column_counts = tile_types[0].unique(
            return_inverse=True, return_counts=True
        )
        terrain_names = tuple(generator.sub_terrains)
        self._type_names = [terrain_names[i] for i in type_ids.tolist()]
        self._columns_by_type = self._type_by_column.argsort()
        self._column_starts = self._column_counts.cumsum(0) - self._column_counts

        # TerrainImporter.terrain_types stores the current column index for each environment.
        self._primary_columns = self._terrain.terrain_types.clone()
        self._primary_types = self._type_by_column[self._primary_columns]
        self._primary_levels = torch.zeros_like(self._primary_columns)
        self._primary_env_counts = torch.bincount(self._primary_types, minlength=len(self._type_names)).clamp_min(1)
        self._primary_level_sums = torch.zeros_like(self._primary_env_counts, dtype=torch.float)

        self._episodes = torch.zeros_like(tile_types, dtype=torch.float)
        self._successes = torch.zeros_like(self._episodes)
        self._last_score_step = env.common_step_counter

    def __call__(
        self,
        env: ManagerBasedRLEnv,
        env_ids: Sequence[int] | torch.Tensor | slice,
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
        log_by_terrain_type: bool = False,
        s_cut: float = 0.8,
        alpha: float = 0.4,
        rho_down: float = 0.5,
        d_up: float | None = None,
        stats_decay: float = 0.95,
        min_episodes: float = 5.0,
    ) -> torch.Tensor | dict[str, torch.Tensor]:
        terrain = self._terrain
        distance, commanded_distance = _terrain_episode_distances(env, env_ids, asset_cfg)
        promotion_distance = terrain.cfg.terrain_generator.size[0] / 2 if d_up is None else d_up
        episode_done = env.reset_buf[env_ids] & (env.episode_length_buf[env_ids] > 0)
        success = episode_done & (distance > promotion_distance)

        # Ignore standing episodes unless the robot already crossed the tile.
        current_columns = terrain.terrain_types[env_ids]
        tile_ids = terrain.terrain_levels[env_ids] * self._episodes.shape[1] + current_columns
        attempted = success | (episode_done & (commanded_distance > 0))
        type_scores = self._update_type_scores(tile_ids, attempted, success, stats_decay, min_episodes)

        primary_types = self._primary_types[env_ids]
        on_primary = self._type_by_column[current_columns] == primary_types
        below_min_distance = episode_done & ~success & (distance < rho_down * commanded_distance)
        primary_levels, mean_primary_levels = self._update_primary_levels(
            env_ids, primary_types, on_primary & success, on_primary & below_min_distance
        )

        # Temporary assignments use the target type's mean difficulty without overwriting primary progress.
        reassign, target_types, target_columns = self._sample_destinations(
            type_scores, primary_types, episode_done, s_cut, alpha
        )
        terrain.assign_env_origins(
            env_ids,
            torch.where(reassign, mean_primary_levels.round().long()[target_types], primary_levels),
            torch.where(reassign, target_columns, self._primary_columns[env_ids]),
        )
        if log_by_terrain_type:
            return self._logs(type_scores, mean_primary_levels)
        return terrain.terrain_levels.float().mean()

    def _update_type_scores(self, tile_ids, attempted, success, stats_decay, min_episodes):
        """Decay counts per episode horizon. Average sampled tiles equally, then average all levels."""
        current_step = self._env.common_step_counter
        decay = stats_decay ** ((current_step - self._last_score_step) / self._env.max_episode_length)
        self._last_score_step = current_step
        self._episodes.mul_(decay).view(-1).index_add_(0, tile_ids, attempted.float())
        self._successes.mul_(decay).view(-1).index_add_(0, tile_ids, success.float())

        enough_samples = self._episodes >= min_episodes
        tile_success_rates = self._successes / self._episodes.clamp_min(min_episodes)
        level_scores = self._mean_by_type(
            self._type_by_column, tile_success_rates * enough_samples, enough_samples.float()
        )
        return level_scores.mean(dim=0)

    def _update_primary_levels(self, env_ids, primary_types, move_up, move_down):
        previous_levels = self._primary_levels[env_ids]
        new_levels = (previous_levels + move_up.long() - move_down.long()).clamp_min(0)
        # Completing the hardest level restarts the robot at a random difficulty.
        num_levels = self._episodes.shape[0]
        new_levels = torch.where(new_levels == num_levels, torch.randint_like(new_levels, num_levels), new_levels)

        # Read the delta before writing back because a slice aliases the stored levels.
        self._primary_level_sums.index_add_(0, primary_types, (new_levels - previous_levels).float())
        self._primary_levels[env_ids] = new_levels
        return new_levels, self._primary_level_sums / self._primary_env_counts

    def _sample_destinations(self, type_scores, primary_types, episode_done, score_threshold, alpha):
        """Sample a type by squared score deficit, then a uniform column of that type."""
        score_deficits = (score_threshold - type_scores).clamp_min(0)
        reassign_prob = (1 - alpha) * (score_deficits.sum() / score_threshold).clamp_max(1)
        primary_scores = type_scores[primary_types]
        eligible = episode_done & (primary_scores >= score_threshold)
        reassign = eligible & (torch.rand_like(primary_scores) < reassign_prob)

        cumulative_weights = score_deficits.square().cumsum(0)
        draw = torch.rand_like(primary_scores) * cumulative_weights[-1]
        target_types = torch.searchsorted(cumulative_weights, draw, right=True)
        target_types = target_types.clamp_max(len(self._type_names) - 1)  # No reassignment if all weights are zero.
        column_offsets = (torch.rand_like(primary_scores) * self._column_counts[target_types]).long()
        return reassign, target_types, self._columns_by_type[self._column_starts[target_types] + column_offsets]

    def _mean_by_type(self, type_ids, values, counts):
        """Group the last dimension by terrain type. Empty groups score zero."""
        value_sums = values.new_zeros((*values.shape[:-1], len(self._type_names)))
        sample_counts = torch.zeros_like(value_sums).index_add_(-1, type_ids, counts)
        return value_sums.index_add_(-1, type_ids, values) / sample_counts.clamp_min(1)

    def _logs(self, type_scores, mean_primary_levels):
        current_levels = self._terrain.terrain_levels.float()
        current_types = self._type_by_column[self._terrain.terrain_types]
        mean_current_levels = self._mean_by_type(current_types, current_levels, torch.ones_like(current_levels))
        logs = {
            "all": current_levels.mean(),
            "reallocated_fraction": (current_types != self._primary_types).float().mean(),
        }
        for index, name in enumerate(self._type_names):
            logs[name] = mean_current_levels[index]
            logs[f"home/{name}"] = mean_primary_levels[index]
            logs[f"success_rate/{name}"] = type_scores[index]
        return logs


@resume_fields("commands.base_velocity.ranges.lin_vel_x", "commands.base_velocity.ranges.lin_vel_y")
def lin_vel_cmd_levels(
    env: ManagerBasedRLEnv,
    env_ids: Sequence[int],
    reward_term_name: str = "track_lin_vel_xy_exp",
    percentage_threshold: float = 0.8,
    max_lin_vel_x_ranges: tuple[float, float] = (-1.5, 1.5),
    max_lin_vel_y_ranges: tuple[float, float] = (-1.5, 1.5),
    velocity_step: float = 0.1,
    lateral_velocity_step: float | None = None,
) -> torch.Tensor:
    """Curriculum based on the linear velocity command levels.

    This term is used to increase the difficulty of the linear velocity command levels when the robot achieves a high reward.

    Returns:
        The maximum linear velocity command level.
    """
    command_term = env.command_manager.get_term("base_velocity")
    ranges = command_term.cfg.ranges
    max_ranges_x = max_lin_vel_x_ranges
    max_ranges_y = max_lin_vel_y_ranges

    if env.common_step_counter % env.max_episode_length == 0:
        reward_term = env.reward_manager.get_term_cfg(reward_term_name)
        reward = torch.mean(env.reward_manager._episode_sums[reward_term_name][env_ids]) / env.max_episode_length_s
        if reward > reward_term.weight * percentage_threshold:
            delta_command = torch.tensor([-velocity_step, velocity_step], device=env.device)
            delta_lateral = delta_command if lateral_velocity_step is None else torch.tensor(
                [-lateral_velocity_step, lateral_velocity_step], device=env.device
            )
            ranges.lin_vel_x = torch.clamp(
                torch.tensor(ranges.lin_vel_x, device=env.device) + delta_command,
                max_ranges_x[0],
                max_ranges_x[1],
            ).tolist()
            ranges.lin_vel_y = torch.clamp(
                torch.tensor(ranges.lin_vel_y, device=env.device) + delta_lateral,
                max_ranges_y[0],
                max_ranges_y[1],
            ).tolist()

    return torch.full((), ranges.lin_vel_x[1], device=env.device)


@resume_fields("commands.base_velocity.ranges.ang_vel_z")
def ang_vel_cmd_levels(
    env: ManagerBasedRLEnv,
    env_ids: Sequence[int],
    reward_term_name: str = "track_ang_vel_z_exp",
    percentage_threshold: float = 0.8,
    max_ang_vel_z_ranges: tuple[float, float] = (-2.0, 2.0),
    velocity_step: float = 0.1,
) -> torch.Tensor:
    """Curriculum based on the angular velocity command levels.

    This term is used to increase the difficulty of the angular velocity command levels when the robot achieves a high reward.

    Returns:
        The maximum angular velocity command level.
    """
    command_term = env.command_manager.get_term("base_velocity")
    ranges = command_term.cfg.ranges
    max_ranges = max_ang_vel_z_ranges

    if env.common_step_counter % env.max_episode_length == 0:
        reward_term = env.reward_manager.get_term_cfg(reward_term_name)
        reward = torch.mean(env.reward_manager._episode_sums[reward_term_name][env_ids]) / env.max_episode_length_s
        if reward > reward_term.weight * percentage_threshold:
            delta_command = torch.tensor([-velocity_step, velocity_step], device=env.device)
            ranges.ang_vel_z = torch.clamp(
                torch.tensor(ranges.ang_vel_z, device=env.device) + delta_command,
                max_ranges[0],
                max_ranges[1],
            ).tolist()

    return torch.full((), ranges.ang_vel_z[1], device=env.device)


@resume_fields("events.{event_term_name}.params.velocity_range")
def push_robot_velocity_levels(
    env: ManagerBasedRLEnv,
    env_ids: Sequence[int],
    event_term_name: str = "push_robot_by_setting_velocity",
    reward_term_name: str = "track_lin_vel_xy_exp",
    percentage_threshold: float = 0.8,
    max_push_velocity_ranges: dict[str, tuple[float, float]] = {"x": (-1.0, 1.0), "y": (-1.0, 1.0)},
    velocity_step: float = 0.1,
) -> torch.Tensor:
    """Curriculum based on the push velocity range.

    This term is used to increase the difficulty of the push event when the robot achieves a high tracking reward.

    Returns:
        The maximum absolute push velocity range.
    """
    event_term = env.event_manager.get_term_cfg(event_term_name)
    velocity_range = event_term.params["velocity_range"]

    if env.common_step_counter % env.max_episode_length == 0:
        reward_term = env.reward_manager.get_term_cfg(reward_term_name)
        reward = torch.mean(env.reward_manager._episode_sums[reward_term_name][env_ids]) / env.max_episode_length_s
        if reward > reward_term.weight * percentage_threshold:
            delta_velocity = torch.tensor([-velocity_step, velocity_step], device=env.device)
            for axis, max_range in max_push_velocity_ranges.items():
                velocity_range[axis] = torch.clamp(
                    torch.tensor(velocity_range[axis], device=env.device) + delta_velocity,
                    max_range[0],
                    max_range[1],
                ).tolist()

    return torch.full((), velocity_range["x"][1], device=env.device)
