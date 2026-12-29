"""Translate supported manager curricula into native MDP2 reset events."""

from isaaclab_experimental import mdp2
from isaaclab_experimental.mdp2 import mdp

from isaaclab.envs.mdp import modify_reward_weight

from locolab.tasks.manager_based.locomotion.velocity.mdp.curriculums import terrain_levels, terrain_levels_patr
from locolab.tasks.manager_based.locomotion.velocity.mdp2.curriculums import bind_terrain

from ..backend import UnsupportedNativeTerm


def bind_curricula(env, task):
    manager = env.curriculum_manager
    levels = None
    for name, cfg in zip(manager.active_terms, manager._term_cfgs):
        p = cfg.params
        if cfg.func is terrain_levels or type(cfg.func) is terrain_levels_patr:
            if levels is not None:
                raise ValueError("Native MDP2 requires one terrain curriculum on generated terrain with origins.")
            levels = bind_terrain(env, task, name, cfg)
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
