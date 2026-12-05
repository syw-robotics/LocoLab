"""Adapt native MDP2 environments to Isaac Lab's first-episode scorer."""

from types import SimpleNamespace

import torch

from ..backend import is_native_mdp2


def as_scoring_env(env):
    """Expose live MDP2 termination flags to Isaac Lab's manager-based scorer."""
    task = env.unwrapped
    if not (getattr(task, "native_task", False) or is_native_mdp2(task.cfg)):
        return env

    groups = getattr(task, "groups", {"": task})
    dt = torch.empty(task.num_envs, device=task.device)
    terms = {}
    limits = {}
    for key, group in groups.items():
        rows = task.rows[key] if hasattr(task, "rows") else slice(None)
        dt[rows] = group.step_dt
        for column, name in enumerate(group._termination_names):
            terms.setdefault(name, []).append((rows, group.transition.termination_terms.torch[:, column]))
        if group._time_limit is not None:
            # TimeLimit has no diagnostics column. The scorer resets all worlds together
            # and only counts first endings, so each group's first deadline is known.
            deadline = group.common_step_counter + group.max_episode_length
            limits.setdefault(group._time_limit, []).append((rows, group, deadline))

    def get_term(name):
        flags = torch.zeros(task.num_envs, dtype=torch.bool, device=task.device)
        for rows, values in terms.get(name, ()):
            flags[rows] = values
        for rows, group, deadline in limits.get(name, ()):
            flags[rows] = group.common_step_counter == deadline
        return flags

    manager = SimpleNamespace(active_terms=list(dict.fromkeys([*terms, *limits])), get_term=get_term)
    view = SimpleNamespace(
        device=task.device,
        num_envs=task.num_envs,
        max_episode_length=max(group.max_episode_length for group in groups.values()),
        step_dt=dt,
        termination_manager=manager,
    )
    return SimpleNamespace(unwrapped=view, reset=env.reset, step=env.step)
