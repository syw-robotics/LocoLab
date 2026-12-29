"""Bind velocity terrain progression and PATR to native reset events."""

from typing import NamedTuple

import torch
from isaaclab_experimental import mdp2
from isaaclab_experimental.mdp2 import mdp

from ..mdp.curriculums import terrain_levels_patr


class TerrainLevelLog(NamedTuple):
    """Events that maintain their own metrics omit the per-world level key."""

    name: str
    by_type: bool
    level_key: mdp2.FieldSelector | None = None


def bind_terrain(env, task, name, cfg):
    p = cfg.params
    terrain = env.scene.terrain
    if terrain is None or terrain.terrain_origins is None:
        raise ValueError("Native MDP2 requires one terrain curriculum on generated terrain with origins.")
    if type(cfg.func) is terrain_levels_patr:
        from .patr import add_patr

        params = p.copy()
        asset = params.pop("asset_cfg", None)
        levels = TerrainLevelLog(name, params.pop("log_by_terrain_type", False))
        add_patr(
            task,
            terrain.cfg.terrain_generator,
            env.cfg.episode_length_s,
            name,
            asset.name if asset else "robot",
            **params,
        )
        return levels
    scene = mdp2.Entity("scene")
    robot = mdp2.Entity(p["asset_cfg"].name if "asset_cfg" in p else "robot")
    task.quantities["distance"] = mdp2.Quantity(
        mdp.distance_from_origin,
        inputs={"root_link_pose_w": robot.root_link_pose_w, "env_origins": scene.env_origins},
    )
    task.quantities["demote_distance"] = mdp2.Quantity(
        mdp.commanded_distance,
        inputs={"command": mdp2.commands.base_velocity},
        params={"duration": env.cfg.episode_length_s, "fraction": 0.5},
    )
    task.events[name] = mdp2.Event(
        mdp.terrain_levels,
        inputs={
            "distance": mdp2.quantities.distance,
            "level_origins": scene.level_origins,
            "demote_distance": mdp2.quantities.demote_distance,
        },
        outputs={"env_origins": scene.env_origins},
        params={"promote_distance": terrain.cfg.terrain_generator.size[0] / 2},
    )
    return TerrainLevelLog(name, p.get("log_by_terrain_type", False), mdp2.term_state(f"events.{name}", "level"))


def terrain_log_weights(terrain, name, by_type):
    """Terrain columns stay fixed. Compute the averaging weights once, including only populated types."""
    prefix = f"Curriculum/{name}"
    rows = {f"{prefix}/all" if by_type else prefix: torch.ones_like(terrain.terrain_levels, dtype=torch.float)}
    if by_type:
        names = tuple(terrain.cfg.terrain_generator.sub_terrains)
        indices = terrain.env_terrain_indices
        for i in indices.unique().tolist():
            rows[f"{prefix}/{names[i]}"] = (indices == i).float()
    weights = torch.stack(list(rows.values()))
    return tuple(rows), weights / weights.sum(dim=1, keepdim=True)
