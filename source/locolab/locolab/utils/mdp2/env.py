"""Run a manager-authored locomotion task on Isaac Lab's MDP2 runtime."""

import copy
import functools
import math
import random

import torch
from isaaclab_experimental import mdp2
from isaaclab_experimental.envs import MDP2Env, MDP2RLEnv, MDP2RLEnvCfg

from isaaclab.envs import ManagerBasedRLEnv, mdp
from isaaclab.managers import (
    ActionManager,
    CommandManager,
    CurriculumManager,
    EventManager,
    RecorderManager,
    RewardManager,
    TerminationManager,
)
from isaaclab.utils.string import string_to_callable

from locolab.tasks.manager_based.locomotion.velocity.mdp import terminations as velocity_dones
from locolab.tasks.manager_based.locomotion.velocity.mdp.events import apply_assistive_force

from .actions import DelayedAction, WarpDelayedAction, position_actions
from .commands import MotionCommand, WarpMotionCommand
from .conversion import convert
from .events import BoundEvent, WarpAssistiveForce, bind_events
from .observations import WarpObservationManager
from .velocity_command import (
    UniformVelocityCommand,
    UniformVelocityCommandByTerrain,
    WarpTerrainVelocityCommand,
    WarpUniformVelocityCommand,
)

_COMMANDS = {
    MotionCommand: WarpMotionCommand,
    UniformVelocityCommand: WarpUniformVelocityCommand,
    UniformVelocityCommandByTerrain: WarpTerrainVelocityCommand,
}


def _with_warp_terms(cfg, implementations, field="class_type"):
    if cfg is None:
        return None
    cfg = copy.copy(cfg)
    entries = cfg if isinstance(cfg, dict) else vars(cfg)
    for name, entry in list(entries.items()):
        cls = getattr(entry, field, None)
        if isinstance(cls, type) and cls in implementations:
            entries[name] = copy.copy(entry)
            setattr(entries[name], field, implementations[cls])
    return cfg


class ManagerTaskMDP2Env(MDP2RLEnv):
    """MDP2 owns physics, action dispatch and reward/termination evaluation.

    Commands, events, observation history and same-step reset callbacks retain the task's
    manager API, also used by symmetry, deployment, curricula and external learners.
    """

    def __init__(self, cfg, **kwargs):
        runtime = copy.copy(cfg)
        for key, value in vars(MDP2RLEnvCfg()).items():
            vars(runtime).setdefault(key, value)
        super().__init__(runtime, **kwargs)
        self.curriculum_manager = CurriculumManager(cfg.curriculum, self)
        self.recorder_manager = RecorderManager(cfg.recorders, self)
        self.observation_manager = WarpObservationManager(cfg.observations, self)
        ManagerBasedRLEnv._configure_gym_env_spaces(self)
        if "startup" in self.event_manager.available_modes:
            self.event_manager.apply(mode="startup")

    @property
    def torch_mdp_terms(self) -> dict[str, list[str]]:
        """Manager computations still used by the selected config. Collected only on request."""
        task = self.cfg.task
        observations = self.observation_manager
        return {
            "actions": [] if self._native_actions else list(self.action_manager.active_terms),
            "commands": [
                n
                for n in self.command_manager.active_terms
                if type(self.command_manager.get_term(n)) not in self._warp_commands.values()
            ],
            "observations": [
                f"{g}.{n}"
                for g, names in observations.active_terms.items()
                for n in names
                if n not in observations.warp_terms[g]
            ],
            "observation_postprocessing": [
                g
                for g in observations.active_terms
                if g not in observations._warp_groups or not observations._warp_groups[g][-1]
            ],
            "rewards": [n for n, use in task.rewards.items() if use.term.warp is None],
            "terminations": [
                n
                for n, use in task.terminations.items()
                if not isinstance(use, mdp2.TimeLimit) and use.term.warp is None
            ],
            "events": [
                n
                for names in self.event_manager.active_terms.values()
                for n in names
                if not isinstance(self.event_manager.get_term_cfg(n).func, (BoundEvent, WarpAssistiveForce))
            ],
            "curriculum": list(self.curriculum_manager.active_terms),
        }

    def _build(self, task, previous=None):
        if previous is not None:
            raise NotImplementedError(
                "Manager-authored tasks take their reward and termination terms from the env config."
            )
        cfg = self.cfg
        self.event_manager = EventManager(
            _with_warp_terms(cfg.events, {apply_assistive_force: WarpAssistiveForce}, "func"), self
        )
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
        cfg.task = mdp2.TaskCfg(actions=actions, rewards=rewards, terminations=terminations)
        super()._build(cfg.task)

    def _step_work(self):
        # Task callbacks read timestamped Isaac Lab data and delayed actuator buffers outside graphs.
        # Advance their Python bookkeeping on each physics step. MDP2 still captures native term runs.
        self._physics_capturable = False
        return super()._step_work()

    def _simulate(self):
        super()._simulate()
        # Managers see the current control step during evaluation and reset. MDP2 increments after reset.
        self.common_step_counter += 1

    def _bind_logs(self):
        if self._native_actions:
            # MDP2 copies the policy input here before applying the action each physics step.
            self.action_manager._action = self.actions.torch
        # Share one reward accumulator with the curriculum and the manager's episode logger.
        names = [op.name.removeprefix("rewards.") for op in self.mdp.ops[mdp2.Phase.REWARDS]]
        self._reward_order = [names.index(name) for name in self.reward_manager.active_terms]
        if self._reward_order == list(range(len(names))):
            self._reward_order = slice(None)
        self.reward_buf = self.transition.rewards.torch
        self.reset_buf = self.transition.done.torch
        self.reset_terminated = self.transition.terminated.torch
        self.reset_time_outs = self.transition.truncated.torch
        self.termination_manager._terminated_buf = self.reset_terminated
        self.termination_manager._truncated_buf = self.reset_time_outs
        self._done_terms = [
            (self.termination_manager.active_terms.index(op.name.removeprefix("terminations.")), i)
            for i, op in enumerate(self.mdp.ops[mdp2.Phase.TERMINATIONS])
        ]
        self._time_limit_index = (
            self.termination_manager.active_terms.index(self._time_limit) if self._time_limit else None
        )

    def step_buffers(self):
        return {
            "episode_rewards": self.reward_manager._episode_sum_buf,
            "last_episode_dones": self.termination_manager._last_episode_dones,
        }

    def _after_evaluate(self):
        terms = self.transition.reward_terms.torch[:, self._reward_order]
        self.reward_manager._episode_sum_buf.add_(terms)
        torch.div(terms, self.step_dt, out=self.reward_manager._step_reward)
        dones = self.termination_manager._term_dones
        for dest, src in self._done_terms:
            dones[:, dest].copy_(self.transition.termination_terms.torch[:, src])
        if self._time_limit_index is not None:
            dones[:, self._time_limit_index].copy_(self.episode_length_buf >= self.max_episode_length)
        last = self.termination_manager._last_episode_dones
        torch.where(self.reset_buf[:, None], dones, last, out=last)

    def _reset_work(self, mask, render=False):
        return [(False, functools.partial(self._reset_worlds, mask))]

    def _reset_worlds(self, mask):
        stepping = mask is self._resets
        if stepping and self.sim.consume_reset_request():
            self.reset_terminated.logical_or_(~self.reset_buf)
            mask.torch.fill_(True)
        ids = mask.torch.nonzero(as_tuple=False).flatten().int()
        if ids.numel():
            if stepping and self.cfg.compute_final_obs:
                self.extras["final_obs"] = self.observation_manager.compute()
            self._reset_idx(ids)
            mdp2.reset(self.mdp, self.state, mask)
            self.sim.forward()
        if stepping:
            self.common_step_counter -= 1

    def _reset_idx(self, ids):
        ManagerBasedRLEnv._reset_idx(self, ids)

    @property
    def _sim_step_counter(self):
        return self.common_step_counter * self.cfg.decimation

    @property
    def max_episode_length(self):
        return math.ceil(self.cfg.episode_length_s / self.step_dt)

    def reset(self, seed=None, options=None):
        if seed == -1:
            seed = random.randint(0, 10000)
        if seed is not None:
            self.observation_manager.reseed(seed)
            for event in self._warp_events:
                event.seed(seed)
            for name in self.action_manager.active_terms:
                action = self.action_manager.get_term(name)
                if isinstance(action, WarpDelayedAction):
                    action._reset_seed = seed
                    action._count.zero_()
            for name in self.command_manager.active_terms:
                command = self.command_manager.get_term(name)
                if type(command) in self._warp_commands.values():
                    command.reseed(seed)
        MDP2Env.reset(self, seed, options)
        self.extras.pop("final_obs", None)
        self.obs_buf = self.observation_manager.compute(update_history=True)
        return self.obs_buf, self.extras

    def step(self, action):
        self.extras.pop("final_obs", None)
        if self._native_actions:
            self.action_manager.prev_action.copy_(self.action_manager.action)
        else:
            self.action_manager.process_action(action)
        self._step_or_replay(action)
        self.command_manager.compute(dt=self.step_dt)
        if "interval" in self.event_manager.active_terms:
            self.event_manager.apply(mode="interval", dt=self.step_dt)
        self.obs_buf = self.observation_manager.compute(update_history=True)
        return self.obs_buf, self.reward_buf, self.reset_terminated, self.reset_time_outs, self.extras
