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
    # compute the mean terrain level
    terrain_level_all = torch.mean(terrain.terrain_levels.float())

    if not log_by_terrain_type:  # return mean terrain level for all terrains
        return terrain_level_all
    else:  # return mean terrain level for each terrain type
        return_dict = {"all": terrain_level_all.item()}
        env_terrain_indices = getattr(terrain, "env_terrain_indices", None)
        if env_terrain_indices is not None:
            for sub_terrain_index, sub_terrain_name in enumerate(terrain.cfg.terrain_generator.sub_terrains.keys()):
                # Find all environments that belong to this sub_terrain type
                mask = env_terrain_indices == sub_terrain_index
                if mask.any():
                    # Get terrain levels for all environments of this sub_terrain type
                    selected_levels = terrain.terrain_levels[mask]
                    return_dict[sub_terrain_name] = torch.mean(selected_levels.float()).item()
                else:
                    raise ValueError(f'No environments of terrain "{sub_terrain_name}" found.')
        else:
            raise ValueError(
                "TerrainImporter does not have `env_terrain_indices` variable. This curriculum function requires"
                " terrain type 'generator' with use_terrain_origins=True."
            )
        return return_dict


class terrain_levels_patr(ManagerTermBase):
    """Reallocate robots at episode reset using ViSiR-Parkour PATR (arXiv:2611.39105).

    Rows are difficulty levels and columns are terrain instances. As in ``terrain_levels``,
    progress is planar displacement from the terrain origin for omnidirectional commands.
    Decayed counts are measured per tile, with ``stats_decay`` retention per episode time limit.
    Tiles below ``min_episodes`` are excluded from the level mean. Unobserved levels score zero.
    """

    def __init__(self, cfg: CurriculumTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._terrain: TerrainImporter = env.scene.terrain
        generator = self._terrain.cfg.terrain_generator
        tile_types = self._terrain.terrain_origin_indices
        if generator is None or not generator.curriculum or tile_types is None:
            raise ValueError("PATR requires a curriculum terrain generator with terrain origins enabled.")

        self._num_levels, self._num_columns = tile_types.shape
        type_ids, self._column_types, self._columns_per_type = tile_types[0].unique(
            return_inverse=True, return_counts=True
        )
        names = tuple(generator.sub_terrains)
        self._type_names = [names[index] for index in type_ids.tolist()]
        self._columns_by_type = self._column_types.argsort()
        self._type_column_starts = self._columns_per_type.cumsum(0) - self._columns_per_type

        self._home_columns = self._terrain.terrain_types.clone()
        self._home_types = self._column_types[self._home_columns]
        self._home_levels = torch.zeros_like(self._home_columns)
        self._home_counts = torch.bincount(self._home_types, minlength=len(self._type_names)).clamp_min(1)
        self._home_level_sums = torch.zeros_like(self._home_counts, dtype=torch.float)
        self._episodes = torch.zeros_like(tile_types, dtype=torch.float)
        self._successes = torch.zeros_like(self._episodes)
        self._last_step = env.common_step_counter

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
        if d_up is None:
            d_up = terrain.cfg.terrain_generator.size[0] / 2
        success = distance > d_up
        completed = env.reset_buf[env_ids] & (env.episode_length_buf[env_ids] > 0)

        columns = terrain.terrain_types[env_ids]
        tiles = terrain.terrain_levels[env_ids] * self._num_columns + columns
        # Keep successful traversals even if the command was resampled to standing before reset.
        traversal = completed & ((commanded_distance > 0) | success)
        decay = stats_decay ** ((env.common_step_counter - self._last_step) / env.max_episode_length)
        self._last_step = env.common_step_counter
        self._episodes.mul_(decay).view(-1).index_add_(0, tiles, traversal.float())
        self._successes.mul_(decay).view(-1).index_add_(0, tiles, (traversal & success).float())
        sampled = self._episodes >= min_episodes
        tile_rates = (self._successes / self._episodes.clamp_min(min_episodes)) * sampled
        tile_counts = self._episodes.new_zeros((self._num_levels, len(self._type_names)))
        tile_counts.index_add_(1, self._column_types, sampled.float())
        level_rates = torch.zeros_like(tile_counts).index_add_(1, self._column_types, tile_rates)
        scores = (level_rates / tile_counts.clamp_min(1)).mean(dim=0)
        priorities = (s_cut - scores).clamp_min(0)

        home_types = self._home_types[env_ids]
        home_levels = self._home_levels[env_ids]
        at_home = completed & (self._column_types[columns] == home_types)
        move_down = (distance < rho_down * commanded_distance) & ~success
        levels = (home_levels + (at_home & success).long() - (at_home & move_down).long()).clamp_min(0)
        levels = torch.where(levels == self._num_levels, torch.randint_like(levels, self._num_levels), levels)
        self._home_levels[env_ids] = levels
        self._home_level_sums.index_add_(0, home_types, (levels - home_levels).float())
        mean_home_levels = self._home_level_sums / self._home_counts

        probability = (1 - alpha) * (priorities.sum() / s_cut).clamp_max(1)
        reallocate = completed & (scores[home_types] >= s_cut) & (torch.rand_like(distance) < probability)
        # Eligible home types have zero priority, so the same destination distribution serves all donors.
        cdf = priorities.square().cumsum(0)
        destinations = torch.searchsorted(cdf, torch.rand_like(distance) * cdf[-1], right=True)
        destinations = destinations.clamp_max(len(self._type_names) - 1)
        offsets = (torch.rand_like(distance) * self._columns_per_type[destinations]).long()
        destination_columns = self._columns_by_type[self._type_column_starts[destinations] + offsets]
        terrain.assign_env_origins(
            env_ids,
            torch.where(reallocate, mean_home_levels.round().long()[destinations], levels),
            torch.where(reallocate, destination_columns, self._home_columns[env_ids]),
        )

        current_levels = terrain.terrain_levels.float()
        if not log_by_terrain_type:
            return current_levels.mean()

        current_types = self._column_types[terrain.terrain_types]
        counts = torch.zeros_like(self._home_level_sums).index_add_(0, current_types, torch.ones_like(current_levels))
        level_sums = torch.zeros_like(counts).index_add_(0, current_types, current_levels)
        mean_levels = level_sums / counts.clamp_min(1)
        logs = {"all": current_levels.mean(), "reallocated_fraction": (current_types != self._home_types).float().mean()}
        for index, name in enumerate(self._type_names):
            logs[name] = mean_levels[index]
            logs[f"home/{name}"] = mean_home_levels[index]
            logs[f"success_rate/{name}"] = scores[index]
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

    reward_term = env.reward_manager.get_term_cfg(reward_term_name)
    reward = torch.mean(env.reward_manager._episode_sums[reward_term_name][env_ids]) / env.max_episode_length_s

    if env.common_step_counter % env.max_episode_length == 0:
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

    return torch.tensor(ranges.lin_vel_x[1], device=env.device)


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

    reward_term = env.reward_manager.get_term_cfg(reward_term_name)
    reward = torch.mean(env.reward_manager._episode_sums[reward_term_name][env_ids]) / env.max_episode_length_s

    if env.common_step_counter % env.max_episode_length == 0:
        if reward > reward_term.weight * percentage_threshold:
            delta_command = torch.tensor([-velocity_step, velocity_step], device=env.device)
            ranges.ang_vel_z = torch.clamp(
                torch.tensor(ranges.ang_vel_z, device=env.device) + delta_command,
                max_ranges[0],
                max_ranges[1],
            ).tolist()

    return torch.tensor(ranges.ang_vel_z[1], device=env.device)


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

    reward_term = env.reward_manager.get_term_cfg(reward_term_name)
    reward = torch.mean(env.reward_manager._episode_sums[reward_term_name][env_ids]) / env.max_episode_length_s

    if env.common_step_counter % env.max_episode_length == 0:
        if reward > reward_term.weight * percentage_threshold:
            delta_velocity = torch.tensor([-velocity_step, velocity_step], device=env.device)
            for axis, max_range in max_push_velocity_ranges.items():
                velocity_range[axis] = torch.clamp(
                    torch.tensor(velocity_range[axis], device=env.device) + delta_velocity,
                    max_range[0],
                    max_range[1],
                ).tolist()

    return torch.tensor(velocity_range["x"][1], device=env.device)
