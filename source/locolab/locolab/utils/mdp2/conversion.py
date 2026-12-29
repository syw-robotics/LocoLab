"""Bind manager terms once, by implementation and the inputs their Warp functions declare."""

import functools
from dataclasses import replace
from types import FunctionType

import torch
import warp as wp
from isaaclab_experimental import mdp2
from isaaclab_experimental.mdp2 import mdp as native

from isaaclab.envs import mdp

from .backend import UnsupportedNativeTerm
from .mdp.rewards import NATIVE_REWARDS, scanned_height, scanned_height_params
from .registry import _PARAM_BINDERS, _TERM_BINDERS, _TERMS, _VELOCITY_COMMANDS
from .registry import warp_for as warp_for

# Only pair implementations with the same units, frame, reduction and gating.
for name in (
    "base_lin_vel",
    "base_ang_vel",
    "projected_gravity",
    "root_pos_w",
    "joint_pos",
    "joint_vel",
    "joint_pos_rel",
    "joint_vel_rel",
):
    _TERMS[getattr(mdp, name)] = getattr(native, name)

for name in NATIVE_REWARDS:
    if hasattr(mdp, name):
        _TERMS[getattr(mdp, name)] = getattr(native, name)

for name in ("bad_orientation", "root_height_below_minimum"):
    _TERMS[getattr(mdp, name)] = getattr(native, name)


def _ids(asset, selection, kind, device):
    ids = getattr(selection, kind + "_ids") if selection else slice(None)
    if isinstance(ids, torch.Tensor):
        return wp.from_torch(ids.to(torch.int32))
    if isinstance(ids, slice):
        ids = range(len(getattr(asset, kind + "_names")))[ids]
    return wp.array(list(ids), dtype=int, device=device)


def has_implementation(func, special=()):
    """Check known functions and term classes. Defer unresolved references to the manager."""
    return not isinstance(func, (FunctionType, type)) or func in _TERMS or func in special


def has_reward_implementation(func):
    return has_implementation(func, _TERM_BINDERS)


def convert(env, cfg, role, path):
    make = functools.partial(role, **({"weight": cfg.weight} if role is mdp2.Reward else {"time_out": cfg.time_out}))
    key = _term_key(cfg)
    binder = _TERM_BINDERS.get(key)
    if binder is not None:
        bound = binder(env, cfg, make, path)
        if bound is not None:
            return bound

    term = _TERMS.get(key)
    if term is not None:
        bound = _bind(env, cfg, term, make, path)
        if bound is not None:
            return bound

    if env.native_execution:
        raise UnsupportedNativeTerm(f"{path} ({key.__name__}): no Warp implementation.")

    # Compat can call the original manager function.
    def compute():
        return cfg.func(env, **cfg.params)

    return make(mdp2.Term(torch=compute, capturable=False))


def _term_key(cfg):
    # Managers instantiate class-based terms before binding their scene-dependent state.
    return cfg.func if isinstance(cfg.func, FunctionType) else type(cfg.func)


def bind_observation(env, cfg, sample_shape, path):
    """Infer vector width from the manager before history and concatenation."""
    term = _TERMS.get(_term_key(cfg))
    if term is None:
        return _unbound(env, cfg, path, "no registered Warp observation")
    if len(sample_shape) != 1:
        return _unbound(env, cfg, path, f"expected a vector observation, got shape {sample_shape}")
    term = replace(term, shape=("worlds", *sample_shape))
    return _bind(env, cfg, term, mdp2.Observation, path)


def _unbound(env, cfg, path, reason):
    """Native needs every input. Compat can keep the original Torch term."""
    if env.native_execution:
        raise UnsupportedNativeTerm(f"{path} ({_term_key(cfg).__name__}): {reason}.")


def _term_params(env, cfg, term):
    """Resolve custom binders and manager state once before matching generic Warp arguments."""
    bind = _PARAM_BINDERS.get(_term_key(cfg))
    params = bind(env, cfg) if bind else {}
    if term is native.base_height_l2 and cfg.params.get("sensor_cfg"):
        term = mdp2.Term(warp=scanned_height)
        params.update(scanned_height_params(env, cfg))
    return term, params


def _bind(env, cfg, term, make, path):
    """Resolve inputs by argument name. An unbound argument leaves this term to the manager."""
    term, params = _term_params(env, cfg, term)
    inputs = {}
    p = cfg.params
    observation = make is mdp2.Observation
    asset_cfg = p.get("asset_cfg")
    robot = mdp2.Entity(asset_cfg.name if asset_cfg else "robot")
    sensor_cfg = p.get("sensor_cfg")
    sensor = mdp2.Entity(sensor_cfg.name) if sensor_cfg else None
    # MDP2 passes a world index, followed by a column index for vector observations.
    indices = 2 if observation else 1
    for name in list(term.warp.compute.input_types)[indices:]:
        if name in term.state or name in params:
            continue
        if name in p:
            params[name] = p[name]
        elif observation and not env.native_execution and name in ("actions", "terminated", "length"):
            # Observation groups are separate MDPs. Read the main task's live buffers.
            source = {
                "actions": env.action_manager.action,
                "terminated": env.reset_terminated,
                "length": env.episode_length_buf,
            }
            params[name] = wp.from_torch(source[name])
        elif name in ("actions", "terminated", "length"):
            inputs[name] = {
                "actions": mdp2.last_action,
                "terminated": mdp2.terminated,
                "length": mdp2.episode_length,
            }[name]
        elif name == "previous":
            params[name] = wp.from_torch(env.action_manager.prev_action)
        elif name in ("gravity_w", "env_origins"):
            inputs[name] = getattr(mdp2.Entity("scene"), name)
        elif name in ("command", "standing"):
            if "command_name" not in p:
                return _unbound(env, cfg, path, f"argument '{name}' requires params['command_name']")
            if env.native_execution and name == "command":
                inputs[name] = getattr(mdp2.commands, p["command_name"])
                continue
            cmd = env.command_manager.get_term(p["command_name"])
            if type(cmd) not in _VELOCITY_COMMANDS:
                return _unbound(env, cfg, path, f"cannot bind '{name}' to {type(cmd).__name__}")
            params[name] = wp.from_torch(cmd.vel_command_b if name == "command" else cmd.is_standing_env)
        elif name in ("joint_ids", "body_ids", "sensor_ids"):
            entity, selection = (sensor, sensor_cfg) if name == "sensor_ids" else (robot, asset_cfg)
            params[name] = _ids(
                env.scene[entity.name], selection, "joint" if name == "joint_ids" else "body", env.device
            )
        elif name == "computed_effort":
            params[name] = env.scene[robot.name].actuators.computed_effort.warp
        elif name == "contact_window":
            cs = env.scene[sensor.name]
            params[name] = env.step_dt + cs._resolve_first_transition_tolerance(None)
        elif (
            sensor
            and sensor.name in env.scene_data.schema.entities
            and name in env.scene_data.schema.entities[sensor.name].fields
        ):
            inputs[name] = getattr(sensor, name)
        elif name in env.scene_data.schema.entities[robot.name].fields:
            inputs[name] = getattr(robot, name)
        else:
            return _unbound(env, cfg, path, f"cannot bind Warp argument '{name}'")
    return make(term, inputs=inputs, params=params)
