"""Bind manager terms once, by implementation and the inputs their Warp functions declare."""

import functools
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

from . import locomotion
from .tracking import motion_term
from .velocity_command import WarpTerrainVelocityCommand, WarpUniformVelocityCommand

# Only pair implementations with the same units, frame, reduction and gating.
_TERMS = {}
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
    rewards.joint_power_l1,
    rewards.joint_deviation_l2,
    rewards.stand_still,
    rewards.feet_air_time,
    rewards.feet_slide,
    rewards.feet_clearance_flat,
    rewards.undesired_contacts,
    terminations.illegal_contact,
    mdp.applied_torque_limits,
    rewards.feet_flight,
    rewards.feet_stumble,
    rewards.feet_air_time_variance,
    rewards.feet_short_swing,
    rewards.feet_gait,
    terminations.terrain_out_of_bounds,
):
    _TERMS[fn] = mdp2.Term(warp=getattr(locomotion, fn.__name__))
_TERMS[rewards.action_smoothness_l2] = locomotion.action_smoothness


def warp_for(manager_func):
    """Register a per-world @wp.func for a manager reward or termination before constructing the env.

    Arguments following the world index bind to config parameters, selected joint/body IDs, or
    named MDP2 scene fields using the same rules as the built-in terms.
    """

    def register(warp_func):
        _TERMS[manager_func] = mdp2.Term(warp=warp_func)
        return warp_func

    return register


def _ids(asset, selection, kind, device):
    ids = getattr(selection, kind + "_ids") if selection else slice(None)
    if isinstance(ids, torch.Tensor):
        return wp.from_torch(ids.to(torch.int32))
    if isinstance(ids, slice):
        ids = range(len(getattr(asset, kind + "_names")))[ids]
    return wp.array(list(ids), dtype=int, device=device)


def convert(env, cfg, role):
    make = functools.partial(role, **({"weight": cfg.weight} if role is mdp2.Reward else {"time_out": cfg.time_out}))
    if cfg.func is tracking.self_collision_cost:
        return make(locomotion.self_collision(env, cfg))
    motion = motion_term(env, cfg, make)
    if motion is not None:
        return motion

    term = _TERMS.get(cfg.func if isinstance(cfg.func, FunctionType) else type(cfg.func))
    p = cfg.params
    if term is not None:
        asset_cfg = p.get("asset_cfg")
        robot = mdp2.Entity(asset_cfg.name if asset_cfg else "robot")
        sensor_cfg = p.get("sensor_cfg")
        sensor = mdp2.Entity(sensor_cfg.name) if sensor_cfg else None
        inputs, params = {}, {}
        if p.get("select_bodies") and cfg.func in (rewards.lin_vel_z_l2, rewards.ang_vel_xy_l2):
            term = mdp2.Term(warp=locomotion.body_velocity_l2)
            params["angular"] = cfg.func is rewards.ang_vel_xy_l2
        elif p.get("select_bodies") and cfg.func is rewards.flat_orientation_l2:
            term = mdp2.Term(warp=locomotion.body_tilt)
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
        for name in list(term.warp.compute.input_types)[1:]:
            if name in term.state or name in params:
                continue
            if name in p:
                params[name] = p[name]
            elif name in ("actions", "terminated", "length"):
                inputs[name] = {
                    "actions": mdp2.last_action,
                    "terminated": mdp2.terminated,
                    "length": mdp2.episode_length,
                }[name]
            elif name == "previous":
                params[name] = wp.from_torch(env.action_manager.prev_action)
            elif name == "gravity_w":
                inputs[name] = mdp2.Entity("scene").gravity_w
            elif name in ("command", "standing"):
                cmd = env.command_manager.get_term(p["command_name"])
                if type(cmd) not in (
                    UniformVelocityCommand,
                    UniformVelocityCommandByTerrain,
                    FlatPatchVelocityCommand,
                    WarpUniformVelocityCommand,
                    WarpTerrainVelocityCommand,
                ):
                    break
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
                break
        else:
            return make(term, inputs=inputs, params=params)

    def compute():
        return cfg.func(env, **p)

    return make(mdp2.Term(torch=compute, capturable=False))
