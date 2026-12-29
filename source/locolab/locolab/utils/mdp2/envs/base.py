"""Build the MDP2 task shared by both manager-based execution paths."""

import copy
import logging
import math

import torch
from isaaclab_experimental import mdp2
from isaaclab_experimental.envs import MDP2RLEnv, MDP2RLEnvCfg

from isaaclab.envs import mdp
from isaaclab.managers import (
    ActionManager,
    CommandManager,
    EventManager,
    ObservationTermCfg,
    RewardManager,
    TerminationManager,
)
from isaaclab.sensors import RayCasterCfg
from isaaclab.utils.string import string_to_callable

from locolab.tasks.manager_based.locomotion.tracking.mdp2.commands import MotionCommand, WarpMotionCommand
from locolab.tasks.manager_based.locomotion.velocity.mdp import terminations as velocity_dones
from locolab.tasks.manager_based.locomotion.velocity.mdp2.actions import DelayedAction, WarpDelayedAction
from locolab.tasks.manager_based.locomotion.velocity.mdp2.commands import (
    UniformVelocityCommand,
    UniformVelocityCommandByTerrain,
    WarpTerrainVelocityCommand,
    WarpUniformVelocityCommand,
)

from ..conversion import convert
from ..mdp.actions import joint_actions
from ..mdp.events import bind_compat_events
from ..mdp.observations import _SCAN_TERMS
from ..sensors.height_scanner import ControlStepRayCaster, bind_ground_scanners

_COMMANDS = {
    MotionCommand: WarpMotionCommand,
    UniformVelocityCommand: WarpUniformVelocityCommand,
    UniformVelocityCommandByTerrain: WarpTerrainVelocityCommand,
}


def _terms(cfg):
    if cfg is not None:
        yield from (cfg if isinstance(cfg, dict) else vars(cfg)).items()


def configure_height_scanner(cfg):
    scan = getattr(cfg.scene, "height_scanner", None)
    if (
        type(scan) is RayCasterCfg
        and scan.class_type == RayCasterCfg().class_type
        and cfg.scene.lazy_sensor_update
        and not scan.debug_vis
        and scan.global_world_only
        and scan.mesh_prim_paths == ["/World/ground"]
        and scan.update_period == cfg.decimation * cfg.sim.dt
        and any(
            isinstance(term, ObservationTermCfg)
            and term.func in _SCAN_TERMS
            and term.params["sensor_cfg"].name == "height_scanner"
            for _, group in _terms(cfg.observations)
            for _, term in _terms(group)
        )
    ):
        cfg.scene = copy.copy(cfg.scene)
        cfg.scene.height_scanner = scan.replace(class_type=ControlStepRayCaster)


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


class ManagerMDP2Env(MDP2RLEnv):
    """Resolve manager callables, robot selections and action layouts once at scene construction."""

    native_execution = False

    def __init__(self, cfg, **kwargs):
        runtime = copy.copy(cfg)
        for key, value in vars(MDP2RLEnvCfg()).items():
            vars(runtime).setdefault(key, value)
        configure_height_scanner(runtime)
        super().__init__(runtime, **kwargs)
        # The plan is known at construction. Isaac Lab captures eligible runs after warmup.
        capture = "disabled"
        if self._capturable:
            capture = "full" if all(capturable for capturable, _ in self._work) else "partial"
        logging.getLogger(__name__).info(
            "MDP2 | manager config | %s | CUDA graph capture plan: %s",
            "native" if self.native_execution else "compat",
            capture,
        )
        scanner = self.scene.sensors.get("height_scanner")
        self._control_scanner = scanner if isinstance(scanner, ControlStepRayCaster) else None

    def _simulate(self):
        super()._simulate()
        # Fused rewards and final observations read bound buffers directly, before reset.
        if self._control_scanner is not None:
            _ = self._control_scanner.data

    def _manager_task(self, previous):
        """Build the common TaskCfg. Native adds the remaining terms, Compat keeps manager callbacks."""
        if previous is not None:
            raise NotImplementedError(
                "Manager-authored tasks take their reward and termination terms from the env config."
            )
        bind_ground_scanners(self.scene)
        cfg = self.cfg
        self.event_manager = EventManager(cfg.events, self)
        if "prestartup" in self.event_manager.available_modes:
            raise ValueError("MDP2 manager tasks cannot apply prestartup USD events after the scene is built.")
        self._warp_commands = dict(_COMMANDS)
        for _, entry in _terms(cfg.commands):
            cls = getattr(entry, "class_type", None)
            native = getattr(cls, "mdp2_class", None)
            if native is not None:
                self._warp_commands[cls] = string_to_callable(native) if isinstance(native, str) else native
        self.command_manager = CommandManager(_with_warp_terms(cfg.commands, self._warp_commands), self)
        self.action_manager = ActionManager(_with_warp_terms(cfg.actions, {DelayedAction: WarpDelayedAction}), self)
        if not self.native_execution:
            # Compat keeps manager scheduling but can still run individual events through Warp.
            self._warp_events = bind_compat_events(self)
        self.termination_manager = TerminationManager(cfg.terminations, self)
        self.reward_manager = RewardManager(cfg.rewards, self)

        actions = joint_actions(self)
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
                terminations[name] = convert(self, term, mdp2.Termination, f"env.terminations.{name}")
        rewards = {
            name: convert(self, self.reward_manager.get_term_cfg(name), mdp2.Reward, f"env.rewards.{name}")
            for name in self.reward_manager.active_terms
        }
        return mdp2.TaskCfg(actions=actions, rewards=rewards, terminations=terminations)

    @property
    def _sim_step_counter(self):
        return self.common_step_counter * self.cfg.decimation

    @property
    def max_episode_length(self):
        return math.ceil(self.cfg.episode_length_s / self.step_dt)
