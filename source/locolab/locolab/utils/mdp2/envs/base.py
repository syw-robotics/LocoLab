"""Build the MDP2 task shared by both manager-based execution paths."""

import copy
import math

import torch
from isaaclab_experimental import mdp2
from isaaclab_experimental.envs import MDP2RLEnv, MDP2RLEnvCfg

from isaaclab.envs import mdp
from isaaclab.managers import (
    ActionManager,
    CommandManager,
    EventManager,
    RewardManager,
    TerminationManager,
)
from isaaclab.utils.string import string_to_callable

from locolab.tasks.manager_based.locomotion.velocity.mdp import terminations as velocity_dones

from ..conversion import convert
from ..mdp.actions import DelayedAction, WarpDelayedAction, position_actions
from ..mdp.commands.motion import MotionCommand, WarpMotionCommand
from ..mdp.commands.velocity import (
    UniformVelocityCommand,
    UniformVelocityCommandByTerrain,
    WarpTerrainVelocityCommand,
    WarpUniformVelocityCommand,
)
from ..mdp.events import bind_events

_COMMANDS = {
    MotionCommand: WarpMotionCommand,
    UniformVelocityCommand: WarpUniformVelocityCommand,
    UniformVelocityCommandByTerrain: WarpTerrainVelocityCommand,
}


def _with_warp_terms(cfg, implementations):
    if cfg is None:
        return None
    cfg = copy.copy(cfg)
    entries = cfg if isinstance(cfg, dict) else vars(cfg)
    for name, entry in list(entries.items()):
        cls = getattr(entry, "class_type", None)
        if isinstance(cls, type) and cls in implementations:
            entries[name] = copy.copy(entry)
            entries[name].class_type = implementations[cls]
    return cfg


class ManagerTermsEnv(MDP2RLEnv):
    """Resolve manager callables, robot selections and action layouts once at scene construction."""

    native_task = False

    def __init__(self, cfg, **kwargs):
        runtime = copy.copy(cfg)
        for key, value in vars(MDP2RLEnvCfg()).items():
            vars(runtime).setdefault(key, value)
        super().__init__(runtime, **kwargs)

    def _manager_task(self, previous):
        if previous is not None:
            raise NotImplementedError(
                "Manager-authored tasks take their reward and termination terms from the env config."
            )
        cfg = self.cfg
        self.event_manager = EventManager(cfg.events, self)
        if "prestartup" in self.event_manager.available_modes:
            raise ValueError("MDP2 manager tasks cannot apply prestartup USD events after the scene is built.")
        self._warp_commands = dict(_COMMANDS)
        entries = cfg.commands if isinstance(cfg.commands, dict) else vars(cfg.commands) if cfg.commands else {}
        for entry in entries.values():
            cls = getattr(entry, "class_type", None)
            native = getattr(cls, "mdp2_class", None)
            if native is not None:
                self._warp_commands[cls] = string_to_callable(native) if isinstance(native, str) else native
        self.command_manager = CommandManager(_with_warp_terms(cfg.commands, self._warp_commands), self)
        self.action_manager = ActionManager(_with_warp_terms(cfg.actions, {DelayedAction: WarpDelayedAction}), self)
        if not self.native_task:
            self._warp_events = bind_events(self)
        self.termination_manager = TerminationManager(cfg.terminations, self)
        self.reward_manager = RewardManager(cfg.rewards, self)

        actions = position_actions(self.action_manager)
        self._native_actions = actions is not None
        if actions is None:

            def apply_action(mask):
                self.action_manager.apply_action()

            actions = {
                "control": mdp2.Action(
                    mdp2.Term(torch=apply_action, shape=("worlds", self.action_manager.total_action_dim))
                )
            }
        terminations = {}
        for name in self.termination_manager.active_terms:
            term = self.termination_manager.get_term_cfg(name)
            if term.func in (mdp.time_out, velocity_dones.time_out) and term.time_out:
                # Play configs use durations beyond MDP2's int32 counter for unbounded playback.
                if self.max_episode_length <= torch.iinfo(torch.int32).max:
                    terminations[name] = mdp2.TimeLimit(cfg.episode_length_s)
            else:
                terminations[name] = convert(self, term, mdp2.Termination)
        rewards = {
            name: convert(self, self.reward_manager.get_term_cfg(name), mdp2.Reward)
            for name in self.reward_manager.active_terms
        }
        return mdp2.TaskCfg(actions=actions, rewards=rewards, terminations=terminations)

    @property
    def _sim_step_counter(self):
        return self.common_step_counter * self.cfg.decimation

    @property
    def max_episode_length(self):
        return math.ceil(self.cfg.episode_length_s / self.step_dt)
