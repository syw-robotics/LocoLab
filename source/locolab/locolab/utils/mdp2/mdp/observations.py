"""Compile raw manager observations as one MDP2 observation group per policy input group."""

import copy
import functools
from typing import NamedTuple

import torch
import warp as wp
from isaaclab_experimental import mdp2
from isaaclab_experimental.mdp2 import mdp as native
from isaaclab_experimental.mdp2 import rng

from isaaclab.envs import mdp
from isaaclab.managers import ObservationManager
from isaaclab.utils.noise import UniformNoiseCfg, uniform_noise
from isaaclab.utils.warp import ProxyArray

from ..backend import UnsupportedNativeTerm
from ..conversion import _ids, _term_key, bind_observation, has_implementation
from ..registry import _VELOCITY_COMMANDS


@wp.func
def _joint(world: int, col: int, values: wp.array2d(dtype=float), joint_ids: wp.array(dtype=int)):
    return values[world, joint_ids[col]]


@wp.func
def _value(world: int, col: int, values: wp.array2d(dtype=float)):
    return values[world, col]


def _vector(kernel, width, *, inputs=None, **params):
    return mdp2.Observation(mdp2.Term(warp=kernel, shape=("worlds", width)), inputs=inputs or {}, params=params)


def _bind_joint(env, cfg, _shape):
    asset = cfg.params.get("asset_cfg")
    robot = mdp2.Entity(asset.name if asset else "robot")
    ids = _ids(env.scene[robot.name], asset, "joint", env.device)
    field = "applied_effort" if cfg.func is mdp.joint_effort else cfg.func.__name__
    return _vector(_joint, len(ids), inputs={"values": getattr(robot, field)}, joint_ids=ids)


def _bind_action(env, cfg, _shape):
    key = cfg.params.get("action_name")
    if env.native_execution and key is None:
        return mdp2.Observation(native.last_action, inputs={"actions": mdp2.last_action})
    act = env.action_manager.get_term(key).raw_actions if key is not None else env.action_manager.action
    return _vector(_value, act.shape[1], values=wp.from_torch(act))


def _bind_command(env, cfg, _shape):
    name = cfg.params.get("command_name")
    if name is None:
        return None
    if env.native_execution:
        return mdp2.Observation(native.generated_commands, inputs={"command": getattr(mdp2.commands, name)})
    cmd = env.command_manager.get_term(name)
    if hasattr(cmd, "mdp2_command_observation"):
        return cmd.mdp2_command_observation()
    if any(getattr(type(cmd), "command", None) is cls.command for cls in _VELOCITY_COMMANDS):
        buffer = cmd.vel_command_b
    else:
        buffer = getattr(cmd, "mdp2_command_buffer", None)
        if buffer is None:
            return None
    return _vector(_value, buffer.shape[1], values=wp.from_torch(buffer))


def _bind_height(_env, cfg, _shape):
    scanner = mdp2.Entity(cfg.params["sensor_cfg"].name)
    return mdp2.Observation(
        native.height_scan,
        inputs={"pos_w": scanner.pos_w, "ray_hits_w": scanner.ray_hits_w},
        params={"offset": cfg.params.get("offset", 0.5)},
    )


# Task packages extend these tables before preflight and construction.
_SCAN_TERMS = [mdp.height_scan]
_BINDERS = {
    mdp.joint_effort: _bind_joint,
    mdp.last_action: _bind_action,
    mdp.generated_commands: _bind_command,
    mdp.height_scan: _bind_height,
}


def has_native_observation(func):
    return has_implementation(func, _BINDERS)


def _postprocessing_issue(cfg, first):
    if cfg.tensor_processors:
        return "tensor processors"
    if cfg.delay_max_lag:
        return "observation delay"
    if cfg.scale is not None and cfg.scale.numel() != 1:
        return "non-scalar scaling"
    if cfg.history_length != first.history_length:
        return "different history lengths within the group"
    if cfg.history_length and (not cfg.flatten_history_dim or cfg.history_newest_first != first.history_newest_first):
        return "unflattened or inconsistent history layout"
    noise = cfg.noise
    if noise is not None and not (
        type(noise) is UniformNoiseCfg
        and noise.func in (uniform_noise, f"{uniform_noise.__module__}:{uniform_noise.__name__}")
        and noise.operation == "add"
        and all(
            isinstance(v, (float, int)) or isinstance(v, torch.Tensor) and v.numel() == 1
            for v in (noise.n_min, noise.n_max)
        )
    ):
        return "noise other than scalar additive uniform noise"
    return None


class WarpObservationGroup(NamedTuple):
    mdp: mdp2.MDP
    state: mdp2.MDPState
    transition: mdp2.Transition
    runs: tuple
    direct: bool


class WarpObservationManager(ObservationManager):
    """Evaluate Warp observations after commands and preserve manager delay/history/modifier semantics."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._warp_groups = {}
        self.native_groups = {}
        self.warp_terms = {}
        self._ray_sensors = {}
        self._history_resets = {}
        for group, names in self.active_terms.items():
            if group in getattr(env, "deferred_observation_groups", ()):
                continue
            self._build_group(env, group, names)

    def _build_group(self, env, group, names):
        """Native groups join the main task. Compat groups compile separately for manager callbacks."""
        configs = self._group_obs_term_cfgs[group]
        shapes = self._group_obs_term_sample_shape[group]
        # Direct output requires a complete, concatenated group with a common history layout.
        direct = self._group_obs_concatenate[group]
        if env.native_execution and not direct:
            raise UnsupportedNativeTerm(f"env.observations.{group} requires concatenated observations.")
        uses = {}
        for name, cfg, shape in zip(names, configs, shapes):
            key = _term_key(cfg)
            bind = _BINDERS.get(key)
            path = f"env.observations.{group}.{name}"
            use = bind(env, cfg, shape[1:]) if bind else bind_observation(env, cfg, shape[1:], path)
            if use is None:
                if env.native_execution:
                    reason = "missing command_name" if bind is _bind_command else "requires WarpMotionCommand"
                    raise UnsupportedNativeTerm(f"{path} ({key.__name__}): {reason}.")
                direct = False
                continue
            uses[name] = use
            if direct and (issue := _postprocessing_issue(cfg, configs[0])):
                if env.native_execution:
                    raise UnsupportedNativeTerm(f"{path} ({key.__name__}) requires the manager for {issue}.")
                direct = False
        self.warp_terms[group] = tuple(uses)
        self._ray_sensors[group] = tuple(
            {env.scene[c.params["sensor_cfg"].name] for c in configs if c.func in _SCAN_TERMS}
        )
        if not uses and not env.native_execution:
            return

        if direct:
            for name, cfg in zip(names, configs):
                uses[name].history_length = cfg.history_length
                uses[name].clip = cfg.clip
                uses[name].scale = float(cfg.scale) if cfg.scale is not None else None
                if cfg.noise is not None:
                    uses[name].noise = mdp2.UniformNoise(float(cfg.noise.n_min), float(cfg.noise.n_max))
        observations = mdp2.ObservationGroup(
            uses,
            concatenate=direct,
            history_by_step=direct and self._group_obs_time_major[group],
            history_newest_first=configs[0].history_newest_first,
        )
        if env.native_execution:
            self.native_groups[group] = observations
        else:
            self._compile_compat_group(env, group, observations)

    def _compile_compat_group(self, env, group, observations):
        names = self.active_terms[group]
        configs = self._group_obs_term_cfgs[group]
        uses = observations.terms
        direct = observations.concatenate
        mask = env._all_envs
        if direct and configs[0].history_length:
            mask = ProxyArray(wp.ones(env.num_envs, dtype=wp.bool, device=env.device))
            self._history_resets[group] = (mask, None)

        builder = mdp2.MDPBuilder(env.scene_data.schema)
        builder.add_task(mdp2.TaskCfg(observations={group: observations}))
        compiled = builder.finalize(device=env.device, backend=mdp2.Backend.WARP)
        state = compiled.state(env.scene_data, seed=env._seed)
        transition = compiled.transition()
        buffers = transition.observations
        if not direct:
            for i, name in enumerate(names):
                if name not in uses:
                    continue
                value = buffers[group + "/" + name].torch
                original = configs[i].func

                @functools.wraps(original)
                def read(env, _value=value, group_name=group, _original=original, **params):
                    if params.get("inspect"):
                        return _original(env, **params)
                    return _value.clone() if not self._group_obs_concatenate[group_name] else _value

                # The manager may modify its config; deployment reads the original function.
                configs[i] = copy.copy(configs[i])
                configs[i].func = read
                self._term_output_specs.pop((group, name), None)
        # evaluate advances MDP2's random streams and history clock. observe writes the actual samples.
        if env.cfg.capture:
            captured = mdp2.CapturedMDP(compiled, state, transition, env.actions, mask)
            evaluate, observe = captured.evaluate, captured.observe
        else:
            evaluate = functools.partial(mdp2.evaluate, compiled, state, transition)
            observe = functools.partial(mdp2.observe, compiled, state, buffers, mask)
        runs = (evaluate, observe) if compiled.streams or group in self._history_resets else (observe,)
        self._warp_groups[group] = WarpObservationGroup(compiled, state, transition, runs, direct)

    def compute_group(self, group_name, update_history=False):
        if group_name in self.native_groups:
            # The environment already wrote this step's noise and history into its observation buffer.
            return self._env.obs_buf[group_name].clone()
        group = self._warp_groups.get(group_name)
        if group is not None:
            mask, history = self._history_resets.get(group_name, (None, None))
            if mask is not None and not update_history:
                # Before the first append, the manager primes a temporary history from the current state.
                if history is None:
                    return super().compute_group(group_name, update_history=False)
                return history.clone()
            # A reset invalidates the ray caster after the last physics update.
            for sensor in self._ray_sensors[group_name]:
                _ = sensor.data
            for run in group.runs:
                run()
            if mask is not None:
                mask.warp.zero_()
                if history is None:
                    self._history_resets[group_name] = (mask, group.transition.observations[group_name].torch)
            if group.direct:
                return group.transition.observations[group_name].torch.clone()
        return super().compute_group(group_name, update_history)

    def reset(self, env_ids=None):
        ids = slice(None) if env_ids is None else env_ids
        for mask, history in self._history_resets.values():
            mask.torch[ids] = True
            if history is not None:
                history[ids] = 0.0
        return super().reset(env_ids)

    def reseed(self, seed):
        for group in self._warp_groups.values():
            mdp = group.mdp
            if mdp.streams:
                group.state.rng.torch.copy_(rng.streams(seed, mdp.streams, mdp.num_worlds, mdp.device))
