"""Keep manager callbacks while Isaac Lab MDP2 runs the simulation and evaluates terms."""

import functools
import logging
import random

import torch
from isaaclab_experimental import mdp2
from isaaclab_experimental.envs import MDP2Env

from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.managers import CurriculumManager, RecorderManager

from locolab.tasks.manager_based.locomotion.velocity.mdp.events import apply_assistive_force
from locolab.tasks.manager_based.locomotion.velocity.mdp2.actions import WarpDelayedAction
from locolab.utils.physics.mesh_queries import install_mesh_queries

from ..mdp.events import BoundEvent
from ..mdp.observations import WarpObservationManager
from .base import ManagerMDP2Env

logger = logging.getLogger(__name__)


class CompatManagerMDP2Env(ManagerMDP2Env):
    """MDP2 owns physics, action dispatch and reward/termination evaluation.

    Commands, events, observation history and same-step reset callbacks retain the task's
    manager API, also used by symmetry, deployment, curricula and external learners.
    """

    def __init__(self, cfg, **kwargs):
        super().__init__(cfg, **kwargs)
        self.curriculum_manager = CurriculumManager(cfg.curriculum, self)
        self.recorder_manager = RecorderManager(cfg.recorders, self)
        self.observation_manager = WarpObservationManager(cfg.observations, self)
        ManagerBasedRLEnv._configure_gym_env_spaces(self)
        if "startup" in self.event_manager.available_modes:
            self.event_manager.apply(mode="startup")
        if logger.isEnabledFor(logging.INFO):
            remaining = {role: names for role, names in self.torch_mdp_terms.items() if names}
            logger.info("MDP2 terms handled by Torch managers: %s", remaining or "none")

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
                if g not in observations._warp_groups or not observations._warp_groups[g].direct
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
                if not isinstance(self.event_manager.get_term_cfg(n).func, (BoundEvent, apply_assistive_force))
            ],
            "curriculum": list(self.curriculum_manager.active_terms),
        }

    def _build(self, task, previous=None):
        self.cfg.task = self._manager_task(previous)
        super()._build(self.cfg.task)
        install_mesh_queries(self.sim.backend_manager.backend)

    @property
    def _simulate_capturable(self):
        # Task callbacks read timestamped Isaac Lab data and delayed actuator buffers outside graphs.
        # Advance their Python bookkeeping on each physics step. MDP2 still captures native term runs.
        return False

    def _simulate(self):
        super()._simulate()
        # Managers see the current control step during evaluation and reset. MDP2 increments after reset.
        self.common_step_counter += 1

    def _end_step(self):
        # ManagerBasedRLEnv collects episode logs at reset instead of accumulating MDP2 statistics.
        MDP2Env._end_step(self)

    def read_logs(self):
        return self.extras.get("log", {})

    def _bind_logs(self):
        if self._native_actions:
            # MDP2 copies the policy input here before applying the action each physics step.
            self.action_manager._action = self.actions.torch
        # Share one reward accumulator with the curriculum and the manager's episode logger.
        names = self._reward_names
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
            (self.termination_manager.active_terms.index(name), i) for i, name in enumerate(self._termination_names)
        ]
        self._time_limit_index = (
            self.termination_manager.active_terms.index(self._time_limit) if self._time_limit else None
        )

    def step_buffers(self):
        buffers = {
            "episode_rewards": self.reward_manager._episode_sum_buf,
            "last_episode_dones": self.termination_manager._last_episode_dones,
        }
        # verify_capture also needs the observations compiled outside the main transition.
        for group in self.observation_manager._warp_groups.values():
            for name, value in group.transition.observations.items():
                buffers[f"observations.{name}"] = value.torch
        return buffers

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

    def _reset_work(self, mask):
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
        # MDP2 evaluates the outgoing episode and calls _reset_worlds before managers sample the next inputs.
        self._step_or_replay(action)
        self.command_manager.compute(dt=self.step_dt)
        if "interval" in self.event_manager.active_terms:
            self.event_manager.apply(mode="interval", dt=self.step_dt)
        self.obs_buf = self.observation_manager.compute(update_history=True)
        return self.obs_buf, self.reward_buf, self.reset_terminated, self.reset_time_outs, self.extras
