"""Compile a manager-authored locomotion task into one native Isaac Lab MDP2 step."""

import logging
from dataclasses import replace

import torch
from isaaclab_experimental import mdp2

from isaaclab.managers import CurriculumManager, ObservationTermCfg, RecorderManager

from locolab.tasks.manager_based.locomotion.velocity.mdp import curriculums as velocity
from locolab.tasks.manager_based.locomotion.velocity.mdp.events import apply_assistive_force

from ..backend import UnsupportedNativeTerm
from ..conversion import has_reward_implementation
from ..mdp.actions import joint_action_reset
from ..mdp.commands.motion import WarpMotionCommand
from ..mdp.commands.velocity import WarpTerrainVelocityCommand, WarpUniformVelocityCommand, velocity_command
from ..mdp.curriculums import bind_curricula, terrain_log_weights
from ..mdp.events import _event, _ranges
from ..mdp.observations import WarpObservationManager, has_native_observation
from .base import ManagerTermsEnv, _terms
from .mesh_queries import install_mesh_queries


class NativeManagerTaskEnv(ManagerTermsEnv):
    """Keep layout metadata for learners while MDP2 owns the entire simulation and reset cycle."""

    native_task = True
    # Subclasses can compute dynamic sensor groups after replay, preserving manager metadata.
    deferred_observation_groups: tuple[str, ...] = ()

    def __init__(self, cfg, **kwargs):
        # Catch play callbacks and unregistered functions before allocating the scene.
        for name, cmd in _terms(cfg.commands):
            if getattr(cmd, "debug_vis", False):
                raise UnsupportedNativeTerm(
                    f"env.commands.{name}.debug_vis=True requires manager visualization callbacks."
                )
            if getattr(cmd, "compute_command_metrics_every_step", False):
                raise UnsupportedNativeTerm(
                    f"env.commands.{name}.compute_command_metrics_every_step=True requires per-step manager updates."
                )
        for name, reward in _terms(cfg.rewards):
            if reward is not None and not has_reward_implementation(reward.func):
                raise UnsupportedNativeTerm(f"env.rewards.{name} has no registered Warp implementation.")
        for group, observations in _terms(cfg.observations):
            if group in self.deferred_observation_groups:
                continue
            for name, term in _terms(observations):
                if not isinstance(term, ObservationTermCfg):
                    continue
                if not has_native_observation(term.func):
                    raise UnsupportedNativeTerm(f"env.observations.{group}.{name} has no native MDP2 implementation.")
        super().__init__(cfg, **kwargs)

    @property
    def torch_mdp_terms(self):
        return {}

    def _build(self, task, previous=None):
        task = self._manager_task(previous)
        self.curriculum_manager = CurriculumManager(self.cfg.curriculum, self)
        self.recorder_manager = RecorderManager(self.cfg.recorders, self)
        if self.recorder_manager.active_terms:
            raise UnsupportedNativeTerm(
                f"env.recorders requires manager callbacks for {self.recorder_manager.active_terms}."
            )
        if not self._native_actions:
            raise UnsupportedNativeTerm(
                "LocoLab can convert only joint position and velocity actions in env.actions to native MDP2."
            )
        for section in ("rewards", "terminations"):
            for name, use in getattr(task, section).items():
                if not isinstance(use, mdp2.TimeLimit) and use.term.warp is None:
                    raise UnsupportedNativeTerm(
                        f"env.{section}.{name} has no Warp implementation for this configuration."
                    )

        commands = {}
        self._motion = None
        for name in self.command_manager.active_terms:
            cmd = self.command_manager.get_term(name)
            if type(cmd) not in (WarpUniformVelocityCommand, WarpTerrainVelocityCommand, WarpMotionCommand):
                raise UnsupportedNativeTerm(
                    f"LocoLab cannot convert env.commands.{name} ({type(cmd).__name__}) to native MDP2."
                )
            if type(cmd) is WarpMotionCommand:
                if self._motion is not None:
                    raise ValueError("Only one motion command can reset the robot.")
                self._motion = cmd
                commands[name], task.events["reset_motion"] = cmd.native_terms()
            else:
                commands[name] = velocity_command(cmd)

        # Velocity ranges change globally at episode-length intervals. Terrain levels change per world on reset.
        terms = self.curriculum_manager._term_cfgs
        self._velocity_levels = bool(terms) and all(
            c.func in (velocity.lin_vel_cmd_levels, velocity.ang_vel_cmd_levels, velocity.push_robot_velocity_levels)
            for c in terms
        )
        levels = None if self._velocity_levels else bind_curricula(self, task)
        self._assist = None
        events = task.events
        for mode, names in self.event_manager.active_terms.items():
            for name in names:
                if name in events:
                    raise ValueError(f"Event {name!r} conflicts with a native curriculum.")
                cfg = self.event_manager.get_term_cfg(name)
                if (
                    mode == "interval"
                    and type(cfg.func) is apply_assistive_force
                    and cfg.is_global_time
                    and cfg.interval_range_s[0] == cfg.interval_range_s[1]
                    and self._assist is None
                ):
                    self._assist = cfg
                    self._until_assist = cfg.interval_range_s[0]
                    continue
                event = _event(self, cfg)
                if (
                    event is None
                    or mode not in ("startup", "reset", "interval")
                    or cfg.is_global_time
                    or cfg.min_step_count_between_reset
                    or not cfg.resample_interval_on_reset
                ):
                    if cfg.params.get("debug_vis"):
                        raise UnsupportedNativeTerm(
                            f"env.events.{name}.params.debug_vis=True requires manager visualization callbacks."
                        )
                    raise UnsupportedNativeTerm(
                        f"LocoLab cannot convert env.events.{name} (mode={mode}) to native MDP2."
                    )
                events[name] = replace(event, mode=mdp2.EventMode[mode.upper()], interval_range_s=cfg.interval_range_s)
        offset = 0
        for name, action in task.actions.items():
            term = self.action_manager.get_term(name)
            previous_actions = self.action_manager.prev_action[:, offset : offset + term.action_dim]
            reset_name = f"reset_action_{name}"
            if reset_name in events:
                raise ValueError(f"Event {reset_name!r} conflicts with the native reset for action {name!r}.")
            events[reset_name] = joint_action_reset(
                term, action, previous_actions, multiple=len(task.actions) > 1
            )
            offset += term.action_dim

        self.observation_manager = WarpObservationManager(self.cfg.observations, self)
        self._scanners = {sensor for sensors in self.observation_manager._ray_sensors.values() for sensor in sensors}
        self.cfg.task = replace(task, commands=commands, observations=self.observation_manager.native_groups)
        super()._build(self.cfg.task)
        install_mesh_queries(self.sim.backend_manager.backend)
        self._levels = self._level_means = None
        if levels is not None:
            key, name, by_type = levels
            if key is None:
                from ..mdp.patr import patr_logs

                self._level_names, self._level_means = patr_logs(self, name, by_type)
            else:
                self._levels = self.state.arrays[key].torch
                self._level_names, self._level_weights = terrain_log_weights(self.scene.terrain, name, by_type)
                self._level_means = self._level_weights.new_zeros(len(self._level_names))
            self._level_sums = torch.zeros_like(self._level_means)
        logging.getLogger(__name__).info(
            "Built native MDP2 task from manager terms. Full step capturable: %s",
            all(capturable for capturable, _ in self._work),
        )
        self.action_manager._action = self.state.actions.torch
        for name in commands:
            cmd = self.command_manager.get_term(name)
            value = self.state.arrays[getattr(mdp2.commands, name)]
            if cmd is self._motion:
                self._motion_window = value.warp
            else:
                cmd.vel_command_b = value.torch
            cmd.time_left = self.state.arrays["timer", f"commands.{name}"].torch

    def _step_work(self):
        work = super()._step_work()
        if self._velocity_levels:
            # Update the ranges before the reset draws new commands and the logger clears the sums.
            work.insert(work.index((True, self._after_evaluate)), (False, self._update_ranges))
        return work

    def _update_ranges(self):
        if (self.common_step_counter + 1) % self.max_episode_length:
            return
        ids = self.transition.done.torch.nonzero().flatten()
        if not ids.numel():
            return
        rewards = self.transition.reward_terms.torch
        for i, name in enumerate(self._reward_names):
            torch.add(self._episode_rewards[i], rewards[:, i], out=self.reward_manager._episode_sums[name])
        # Managers count the step before reset, MDP2 counts it after reset.
        self.common_step_counter += 1
        self.curriculum_manager.compute(ids)
        self.common_step_counter -= 1
        self._sync_bounds()

    def _sync_bounds(self):
        # Update the arrays in place so graph replays see curriculum and checkpoint changes.
        r = self.command_manager.get_term("base_velocity").cfg.ranges
        self.cfg.task.commands["base_velocity"].params["bounds"].assign(
            [(r.lin_vel_x, r.lin_vel_y, r.ang_vel_z, r.heading or (0.0, 0.0))]
        )
        for c in self.curriculum_manager._term_cfgs:
            if c.func is velocity.push_robot_velocity_levels:
                name = c.params["event_term_name"]
                limits = self.event_manager.get_term_cfg(name).params["velocity_range"]
                self.cfg.task.events[name].params["limits"].assign([_ranges(limits)])
        self._velocity_logs = self.curriculum_manager.reset()

    def reset(self, seed=None, options=None):
        if self._velocity_levels:
            self.reward_manager._episode_sum_buf.zero_()
            self.curriculum_manager.compute()
            self._sync_bounds()
        result = super().reset(seed, options)
        if self._assist is not None:
            self._assist.func.reset()
        return result

    def _simulate(self):
        self.action_manager.prev_action.copy_(self.state.actions.torch)
        super()._simulate()

    def _commit(self, mask):
        # A clip wrap writes the robot state but keeps the episode, action and observation histories.
        super()._commit(self._motion.writes if self._motion is not None else mask)
        if self._motion is not None:
            self._motion.update_relative_body_poses()
            self._motion.gather(self._motion_window)
        # Reset invalidates ray hits. Refresh them at the new pose before observing.
        for sensor in self._scanners:
            _ = sensor.data
        if self._levels is not None:
            self.scene.terrain.terrain_levels.copy_(self._levels)
            torch.mv(self._level_weights, self._levels, out=self._level_means)
        if self._level_means is not None and mask is self._resets:
            self._level_sums.add_(self._level_means)

    def step(self, action):
        result = super().step(action)
        if self._velocity_levels:
            self.extras["log"].update(self._velocity_logs)
        if self._level_means is not None:
            self.extras["log"].update(zip(self._level_names, self._level_means.clone()))
        return result

    def read_logs(self):
        steps = self._log_steps
        logs = super().read_logs()
        if self._velocity_levels:
            logs.update(self._velocity_logs)
        if self._level_means is not None:
            values = self._level_sums / steps if steps else self._level_means.clone()
            logs.update(zip(self._level_names, values))
            self._level_sums.zero_()
        return logs

    def _end_step(self):
        if self._runs is not None and self._simulate_capturable:
            # Newton's outer replay skips ArticulationData.update's host-side cache invalidation.
            # Command metrics and other manager readers must see this step's base velocities.
            self.sim.backend_manager.backend.timestamp += 1
        super()._end_step()
        if self._assist is not None:
            self._until_assist -= self.step_dt
            if self._until_assist < 1.0e-6:
                self._until_assist = self._assist.interval_range_s[0]
                self._assist.func(self, None, **self._assist.params)
            else:
                self._assist.func.reset()
