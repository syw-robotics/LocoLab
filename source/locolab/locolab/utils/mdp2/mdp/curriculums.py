"""Translate supported manager curricula into native MDP2 reset events."""

import torch
from isaaclab_experimental import mdp2
from isaaclab_experimental.mdp2 import mdp

from isaaclab.envs.mdp import modify_reward_weight

from locolab.tasks.manager_based.locomotion.velocity.mdp.curriculums import terrain_levels, terrain_levels_patr

from ..backend import UnsupportedNativeTerm


def bind_curricula(env, task):
    manager = env.curriculum_manager
    levels = None
    for name, cfg in zip(manager.active_terms, manager._term_cfgs):
        p = cfg.params
        if cfg.func is terrain_levels or type(cfg.func) is terrain_levels_patr:
            terrain = env.scene.terrain
            if levels is not None or terrain is None or terrain.terrain_origins is None:
                raise ValueError("Native MDP2 requires one terrain curriculum on generated terrain with origins.")
            if type(cfg.func) is terrain_levels_patr:
                from .patr import add_patr

                params = p.copy()
                asset = params.pop("asset_cfg", None)
                levels = None, name, params.pop("log_by_terrain_type", False)
                add_patr(
                    task,
                    terrain.cfg.terrain_generator,
                    env.cfg.episode_length_s,
                    name,
                    asset.name if asset else "robot",
                    **params,
                )
                continue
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
            levels = mdp2.term_state(f"events.{name}", "level"), name, p.get("log_by_terrain_type", False)
        elif type(cfg.func) is modify_reward_weight:
            reward = task.rewards[p["term_name"]]
            if reward.scale is not None:
                raise ValueError(f"Multiple native schedules for reward {p['term_name']!r}.")
            task.events[name] = mdp2.Event(
                mdp.step_threshold, inputs={"steps": mdp2.steps}, params={"num_steps": p["num_steps"]}
            )
            scale = f"{name}_weight"
            task.quantities[scale] = mdp2.Quantity(
                mdp.interpolate,
                inputs={"fraction": mdp2.term_state(f"events.{name}", "fraction")},
                params={"initial": float(reward.weight), "final": float(p["weight"])},
                record=f"Curriculum/{name}",
            )
            reward.weight = 1.0
            reward.scale = getattr(mdp2.quantities, scale)
        else:
            raise UnsupportedNativeTerm(f"LocoLab cannot convert env.curriculum.{name} to a native MDP2 reset event.")
    for reward in task.rewards.values():
        if reward.scale is None:
            reward.weight = mdp2.Tunable(reward.weight)
    return levels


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
