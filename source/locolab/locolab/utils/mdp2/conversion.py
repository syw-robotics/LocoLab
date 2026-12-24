"""Bind manager terms once, by implementation and the inputs their Warp functions declare."""

import functools
from dataclasses import replace
from types import FunctionType

import torch
import warp as wp
from isaaclab_experimental import mdp2
from isaaclab_experimental.mdp2 import mdp as native

from isaaclab.envs import mdp

from locolab.tasks.manager_based.locomotion.tracking.mdp import rewards as tracking
from locolab.tasks.manager_based.locomotion.velocity.mdp import rewards, terminations
from locolab.tasks.manager_based.locomotion.velocity.mdp.commands.flat_patch_velocity_command import (
    FlatPatchVelocityCommand,
)
from locolab.tasks.manager_based.locomotion.velocity.mdp.commands.velocity_command import (
    UniformVelocityCommand,
    UniformVelocityCommandByTerrain,
)

from .mdp import locomotion
from .mdp.commands.velocity import WarpTerrainVelocityCommand, WarpUniformVelocityCommand
from .mdp.tracking import _MOTION_TERMS, motion_term

# Only pair implementations with the same units, frame, reduction and gating.
_TERMS = {}
_PARAM_BINDERS = {}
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

for name in (
    "action_rate_l2",
    "is_alive",
    "is_terminated",
    "joint_vel_l2",
    "joint_acc_l2",
    "joint_torques_l2",
    "joint_deviation_l1",
    "joint_pos_limits",
    "flat_orientation_l2",
    "lin_vel_z_l2",
    "ang_vel_xy_l2",
    "base_height_l2",
    "track_lin_vel_xy_exp",
    "track_ang_vel_z_exp",
    "track_lin_vel_xy_yaw_frame_exp",
    "track_ang_vel_z_world_exp",
):
    for module in (rewards, mdp):
        if hasattr(module, name):
            _TERMS[getattr(module, name)] = getattr(native, name)

for name in ("bad_orientation", "root_height_below_minimum"):
    for module in (mdp, terminations):
        _TERMS[getattr(module, name)] = getattr(native, name)

for fn in (
    rewards.body_lin_vel_z_w_l2,
    rewards.body_ang_vel_xy_w_l2,
    rewards.body_flat_orientation_l2,
    rewards.joint_power_l1,
    rewards.joint_deviation_l2,
    rewards.stand_still,
    rewards.feet_air_time,
    rewards.feet_slide,
    rewards.feet_soft_landing,
    rewards.feet_clearance_flat,
    rewards.undesired_contacts,
    terminations.illegal_contact,
    mdp.applied_torque_limits,
    rewards.track_planar_velocity,
    rewards.wheel_contact_pattern,
    rewards.wheel_lateral_slip,
    rewards.feet_standing_contact,
    rewards.feet_flight,
    rewards.feet_stumble,
    rewards.feet_air_time_variance,
    rewards.feet_short_swing,
    rewards.feet_gait,
    terminations.terrain_out_of_bounds,
):
    _TERMS[fn] = mdp2.Term(warp=getattr(locomotion, fn.__name__))
_TERMS[rewards.action_smoothness_l2] = locomotion.action_smoothness


def warp_for(manager_func, *, bind=None):
    """Pair a manager implementation with its Warp function before constructing the env.

    Rewards and terminations take a world index. Vector observations take world and column
    indices. Optional bind(env, params) supplies additional per-scene parameters.
    Remaining arguments bind to config parameters, selected IDs or MDP2 scene fields.
    """

    def register(warp_func):
        _TERMS[manager_func] = mdp2.Term(warp=warp_func)
        _PARAM_BINDERS[manager_func] = bind
        return warp_func

    return register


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
    return func is tracking.self_collision_cost or has_implementation(func, _MOTION_TERMS)


def convert(env, cfg, role):
    make = functools.partial(role, **({"weight": cfg.weight} if role is mdp2.Reward else {"time_out": cfg.time_out}))
    if cfg.func is tracking.self_collision_cost:
        return make(locomotion.self_collision(env, cfg))
    motion = motion_term(env, cfg, make)
    if motion is not None:
        return motion

    term = _registered_term(cfg)
    if term is not None:
        bound = _bind(env, cfg, term, make)
        if bound is not None:
            return bound

    def compute():
        return cfg.func(env, **cfg.params)

    return make(mdp2.Term(torch=compute, capturable=False))


def _registered_term(cfg):
    return _TERMS.get(cfg.func if isinstance(cfg.func, FunctionType) else type(cfg.func))


def bind_observation(env, cfg, sample_shape):
    """Infer vector width from the manager before history and concatenation."""
    term = _registered_term(cfg)
    if term is None or len(sample_shape) != 1:
        return None
    term = replace(term, shape=("worlds", *sample_shape))
    return _bind(env, cfg, term, mdp2.Observation)


def _bind(env, cfg, term, make):
    p = cfg.params
    observation = make is mdp2.Observation
    asset_cfg = p.get("asset_cfg")
    robot = mdp2.Entity(asset_cfg.name if asset_cfg else "robot")
    sensor_cfg = p.get("sensor_cfg")
    sensor = mdp2.Entity(sensor_cfg.name) if sensor_cfg else None
    bind = _PARAM_BINDERS.get(cfg.func if isinstance(cfg.func, FunctionType) else type(cfg.func))
    inputs, params = {}, bind(env, p) if bind else {}
    if cfg.func is rewards.body_flat_orientation_l2:
        params["contacts"] = (
            env.scene[sensor.name].data.current_contact_time.warp
            if sensor
            else wp.empty((0, 0), dtype=float, device=env.device)
        )
        params["contact_ids"] = (
            _ids(env.scene[sensor.name], sensor_cfg, "body", env.device)
            if sensor
            else wp.empty(0, dtype=int, device=env.device)
        )
    elif term is native.base_height_l2 and sensor:
        term = mdp2.Term(warp=locomotion.scanned_height)
        params["rays"] = env.scene[sensor.name].data.ray_hits_w.warp
        indices = getattr(cfg.func, "_ray_indices", None)
        params["indices"] = (
            wp.array(range(params["rays"].shape[1]), dtype=int, device=env.device)
            if indices is None
            else wp.from_torch(indices.int())
        )
    elif type(cfg.func) is terminations.terrain_out_of_bounds:
        distance = p.get("out_of_bounds_distance", 4.0)
        params.update(x_limit=cfg.func._half_width + distance, y_limit=cfg.func._half_height + distance)
    elif type(cfg.func) is rewards.feet_gait:
        params.update(dt=env.step_dt, phase_offsets=wp.from_torch(cfg.func._phase_offsets.flatten()))
        if p.get("command_name") is None:
            params["standing"] = wp.empty(0, dtype=bool, device=env.device)
    # MDP2 passes a world index, followed by a column index for vector observations.
    indices = 2 if observation else 1
    for name in list(term.warp.compute.input_types)[indices:]:
        if name in term.state or name in params:
            continue
        if name in p:
            params[name] = p[name]
        elif observation and not env.native_task and name in ("actions", "terminated", "length"):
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
                return None
            if env.native_task and name == "command":
                inputs[name] = getattr(mdp2.commands, p["command_name"])
                continue
            cmd = env.command_manager.get_term(p["command_name"])
            if type(cmd) not in (
                UniformVelocityCommand,
                UniformVelocityCommandByTerrain,
                FlatPatchVelocityCommand,
                WarpUniformVelocityCommand,
                WarpTerrainVelocityCommand,
            ):
                return None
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
            return None
    return make(term, inputs=inputs, params=params)
