"""Per-simulation control intervals for Isaac Lab's native MDP2SplitEnv."""

from functools import cached_property

from isaaclab_experimental.envs import MDP2RLEnvCfg, MDP2SplitEnv


class _GroupCfg(MDP2RLEnvCfg):
    """Resolve the physics interval once, before a group's scene and MDP are built."""

    def __init__(self, cfg):
        vars(self).update(vars(cfg))
        self.default_decimation = vars(self).pop("decimation")

    @cached_property
    def decimation(self):
        # MDP2SplitEnv gives each copy its own single-subtask split before building the group.
        (name,) = self.task.subtasks
        return self.group_decimation.get(name, self.default_decimation)


def create_split_env(cfg):
    intervals = cfg.group_decimation
    if not isinstance(intervals, dict) or intervals.keys() - cfg.task.subtasks.keys():
        raise ValueError(f"group_decimation must map group names from {list(cfg.task.subtasks)} to physics steps.")
    if any(type(steps) is not int or steps < 1 for steps in intervals.values()):
        raise ValueError("Each group decimation must be a positive integer.")
    env = MDP2SplitEnv(cfg=_GroupCfg(cfg))
    env.cfg = cfg
    return env
