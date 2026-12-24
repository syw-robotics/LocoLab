"""Compile raw manager observations as one MDP2 observation group per policy input group."""

import copy
import functools

import torch
import warp as wp
from isaaclab_experimental import mdp2
from isaaclab_experimental.mdp2 import mdp as native
from isaaclab_experimental.mdp2 import rng

from isaaclab.envs import mdp
from isaaclab.managers import ObservationManager
from isaaclab.utils.noise import UniformNoiseCfg, uniform_noise
from isaaclab.utils.warp import ProxyArray

from locolab.tasks.manager_based.locomotion.tracking.mdp import observations as tracking
from locolab.tasks.manager_based.locomotion.velocity.mdp import observations as velocity
from locolab.tasks.manager_based.locomotion.velocity.mdp.commands.flat_patch_velocity_command import (
    FlatPatchVelocityCommand,
)
from locolab.tasks.manager_based.locomotion.velocity.mdp.commands.velocity_command import UniformVelocityCommand
from locolab.utils.terrains.ceiling import clearance

from ..backend import UnsupportedNativeTerm
from ..conversion import _ids, bind_observation, has_implementation
from .commands.motion import WarpMotionCommand


@wp.func
def _joint(world: int, col: int, values: wp.array2d(dtype=float), joint_ids: wp.array(dtype=int)):
    return values[world, joint_ids[col]]


@wp.func
def _biased(
    world: int,
    col: int,
    joint_pos: wp.array2d(dtype=float),
    default_joint_pos: wp.array2d(dtype=float),
    bias: wp.array2d(dtype=float),
    joint_ids: wp.array(dtype=int),
):
    j = joint_ids[col]
    return (joint_pos[world, j] + bias[world, j]) - default_joint_pos[world, j]


@wp.func
def _value(world: int, col: int, values: wp.array2d(dtype=float)):
    return values[world, col]


@wp.func
def _feet(world: int, col: int, forces: wp.array2d(dtype=wp.vec3), ids: wp.array(dtype=int), flag: bool):
    if flag:
        f = forces[world, ids[col]]
        return wp.where(wp.max(f[0], wp.max(f[1], f[2])) > 1.0, 0.5, -0.5)
    return forces[world, ids[col // 3]][col % 3]


@wp.func
def _relative(
    world: int,
    col: int,
    pose: wp.array2d(dtype=wp.transform),
    frames: wp.array(dtype=wp.int64),
    positions: wp.array2d(dtype=wp.vec3),
    rotations: wp.array2d(dtype=wp.quat),
    origins: wp.array(dtype=wp.vec3),
    bodies: wp.array(dtype=wp.int64),
    anchor: int,
    ref_anchor: int,
    reference: bool,
    orientation: bool,
):
    base = pose[world, anchor]
    f = frames[world]
    if orientation:
        q = wp.quat_identity()
        if reference:
            q = rotations[f, ref_anchor]
        else:
            q = wp.transform_get_rotation(pose[world, bodies[col // 6]])
        mat = wp.quat_to_matrix(wp.quat_inverse(wp.transform_get_rotation(base)) * q)
        return mat[(col % 6) // 2, col % 2]
    p = wp.vec3()
    if reference:
        p = positions[f, ref_anchor] + origins[world]
    else:
        p = wp.transform_get_translation(pose[world, bodies[col // 3]])
    return wp.quat_rotate_inv(wp.transform_get_rotation(base), p - wp.transform_get_translation(base))[col % 3]


@wp.func
def _phase(world: int, col: int, length: wp.array(dtype=wp.int32), dt: float, period: float):
    angle = (float(length[world]) * dt % period) / period * 2.0 * wp.pi
    return wp.where(col == 0, wp.sin(angle), wp.cos(angle))


def has_native_observation(func):
    # These bindings need scene data beyond the generic @warp_for inputs.
    return has_implementation(
        func,
        (
            mdp.joint_effort,
            velocity.joint_acc,
            velocity.joint_pos_rel_biased,
            mdp.last_action,
            mdp.generated_commands,
            tracking.motion_anchor_pos_b,
            tracking.motion_anchor_ori_b,
            tracking.robot_body_pos_b,
            tracking.robot_body_ori_b,
            mdp.height_scan,
            velocity.ceiling_clearance,
            velocity.gait_phase,
            velocity.feet_contact_flag,
            velocity.feet_contact_forces,
        ),
    )


def _observation(env, cfg, sample_shape):
    fn, p = cfg.func, cfg.params
    asset = p.get("asset_cfg")
    robot = mdp2.Entity(asset.name if asset else "robot")
    inputs, params = {}, {}
    if fn in (mdp.joint_effort, velocity.joint_acc) or type(fn) is velocity.joint_pos_rel_biased:
        ids = _ids(env.scene[robot.name], asset, "joint", env.device)
        params["joint_ids"] = ids
        width = len(ids)
        if type(fn) is velocity.joint_pos_rel_biased:
            kernel = _biased
            params["bias"] = wp.from_torch(fn._bias)
            inputs.update(joint_pos=robot.joint_pos, default_joint_pos=robot.default_joint_pos)
        else:
            kernel = _joint
            inputs["values"] = getattr(robot, "applied_effort" if fn is mdp.joint_effort else fn.__name__)
    elif fn is mdp.last_action:
        key = p.get("action_name")
        if env.native_task and key is None:
            return mdp2.Observation(native.last_action, inputs={"actions": mdp2.last_action})
        act = env.action_manager.get_term(key).raw_actions if key is not None else env.action_manager.action
        kernel, width = _value, act.shape[1]
        params["values"] = wp.from_torch(act)
    elif fn is mdp.generated_commands and p.get("command_name") is not None:
        if env.native_task:
            return mdp2.Observation(
                native.generated_commands, inputs={"command": getattr(mdp2.commands, p["command_name"])}
            )
        cmd = env.command_manager.get_term(p["command_name"])
        if isinstance(cmd, WarpMotionCommand):
            return mdp2.Observation(mdp2.Term(warp=cmd.gather, shape=("worlds", cmd.command_dim)))
        if getattr(type(cmd), "command", None) in (UniformVelocityCommand.command, FlatPatchVelocityCommand.command):
            buffer = cmd.vel_command_b
        else:
            buffer = getattr(cmd, "mdp2_command_buffer", None)
            if buffer is None:
                return None
        kernel, width = _value, buffer.shape[1]
        params["values"] = wp.from_torch(buffer)
    elif fn in (
        tracking.motion_anchor_pos_b,
        tracking.motion_anchor_ori_b,
        tracking.robot_body_pos_b,
        tracking.robot_body_ori_b,
    ):
        cmd = env.command_manager.get_term(p["command_name"])
        if not isinstance(cmd, WarpMotionCommand):
            return None
        reference = fn in (tracking.motion_anchor_pos_b, tracking.motion_anchor_ori_b)
        orientation = fn in (tracking.motion_anchor_ori_b, tracking.robot_body_ori_b)
        kernel, width = _relative, (6 if orientation else 3) * (1 if reference else cmd.num_bodies)
        inputs.update(pose=mdp2.Entity(cmd.cfg.asset_name).body_link_pose_w, origins=mdp2.Entity("scene").env_origins)
        params.update(
            frames=cmd._frames_wp,
            positions=wp.from_torch(cmd.motion.body_pos_w, dtype=wp.vec3),
            rotations=wp.from_torch(cmd.motion.body_quat_w, dtype=wp.quat),
            bodies=wp.from_torch(cmd.body_ids),
            anchor=cmd.robot_anchor_body_index,
            ref_anchor=cmd.motion_anchor_body_index,
            reference=reference,
            orientation=orientation,
        )
    elif fn is velocity.gait_phase:
        kernel, width = _phase, 2
        if env.native_task:
            inputs["length"] = mdp2.episode_length
        else:
            params["length"] = wp.from_torch(env.episode_length_buf)
        params.update(dt=env.step_dt, period=p["period"])
    elif fn is mdp.height_scan:
        scanner = mdp2.Entity(p["sensor_cfg"].name)
        return mdp2.Observation(
            native.height_scan,
            inputs={"pos_w": scanner.pos_w, "ray_hits_w": scanner.ray_hits_w},
            params={"offset": p.get("offset", 0.5)},
        )
    elif fn is velocity.ceiling_clearance:
        kernel, width = clearance, sample_shape[0]
        inputs["ray_hits_w"] = mdp2.Entity(p["sensor_cfg"].name).ray_hits_w
        grid = getattr(env.scene.terrain, "ceiling_map", None)
        heights, x0, y0 = grid if grid is not None else (wp.empty((0, 0), dtype=float, device=env.device), 0, 0)
        params.update(heights=heights, x0=x0, y0=y0, max_clearance=p.get("max_clearance", 2.0))
    elif fn in (velocity.feet_contact_flag, velocity.feet_contact_forces):
        sensor = p["sensor_cfg"]
        ids = _ids(env.scene[sensor.name], sensor, "body", env.device)
        flag = fn is velocity.feet_contact_flag
        kernel, width = _feet, len(ids) * (1 if flag else 3)
        inputs["forces"] = mdp2.Entity(sensor.name).net_forces_w
        params.update(ids=ids, flag=flag)
    else:
        return bind_observation(env, cfg, sample_shape)
    return mdp2.Observation(mdp2.Term(warp=kernel, shape=("worlds", width)), inputs=inputs, params=params)


def _simple(cfg):
    noise = cfg.noise
    return (
        not cfg.tensor_processors
        and not cfg.delay_max_lag
        and (cfg.scale is None or cfg.scale.numel() == 1)
        and (
            noise is None
            or (
                type(noise) is UniformNoiseCfg
                and noise.func in (uniform_noise, f"{uniform_noise.__module__}:{uniform_noise.__name__}")
                and noise.operation == "add"
                and all(
                    isinstance(v, (float, int)) or isinstance(v, torch.Tensor) and v.numel() == 1
                    for v in (noise.n_min, noise.n_max)
                )
            )
        )
    )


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
            configs = self._group_obs_term_cfgs[group]
            shapes = self._group_obs_term_sample_shape[group]
            uses = {
                name: use
                for name, cfg, shape in zip(names, configs, shapes)
                if (use := _observation(env, cfg, shape[1:])) is not None
            }
            self.warp_terms[group] = tuple(uses)
            self._ray_sensors[group] = tuple(
                {
                    env.scene[c.params["sensor_cfg"].name]
                    for c in configs
                    if c.func in (mdp.height_scan, velocity.ceiling_clearance)
                }
            )
            if not uses and not env.native_task:
                continue
            direct = (
                len(uses) == len(names) and self._group_obs_concatenate[group] and all(_simple(cfg) for cfg in configs)
            )
            history = configs[0].history_length
            newest_first = configs[0].history_newest_first
            direct = direct and all(
                cfg.history_length == history
                and (not history or cfg.flatten_history_dim and cfg.history_newest_first == newest_first)
                for cfg in configs
            )
            mask = env._all_envs
            if direct and history and not env.native_task:
                mask = ProxyArray(wp.ones(env.num_envs, dtype=wp.bool, device=env.device))
                self._history_resets[group] = (mask, None)
            if direct:
                for name, cfg in zip(names, configs):
                    uses[name].history_length = history
                    uses[name].clip = cfg.clip
                    uses[name].scale = float(cfg.scale) if cfg.scale is not None else None
                    if cfg.noise is not None:
                        uses[name].noise = mdp2.UniformNoise(float(cfg.noise.n_min), float(cfg.noise.n_max))
            observations = mdp2.ObservationGroup(
                uses,
                concatenate=direct,
                history_by_step=direct and self._group_obs_time_major[group],
                history_newest_first=newest_first,
            )
            if env.native_task:
                if not direct:
                    missing = [name for name in names if name not in uses]
                    detail = f"terms {missing}" if missing else "observation postprocessing"
                    raise UnsupportedNativeTerm(f"env.observations.{group} requires the manager for {detail}.")
                self.native_groups[group] = observations
                continue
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
            self._warp_groups[group] = (compiled, state, transition, runs, direct)

    def compute_group(self, group_name, update_history=False):
        if group_name in self.native_groups:
            # The environment already wrote this step's noise and history into its observation buffer.
            return self._env.obs_buf[group_name].clone()
        if group_name in self._warp_groups:
            _, _, transition, runs, direct = self._warp_groups[group_name]
            mask, history = self._history_resets.get(group_name, (None, None))
            if mask is not None and not update_history:
                # Before the first append, the manager primes a temporary history from the current state.
                if history is None:
                    return super().compute_group(group_name, update_history=False)
                return history.clone()
            # A reset invalidates the ray caster after the last physics update.
            for sensor in self._ray_sensors[group_name]:
                _ = sensor.data
            for run in runs:
                run()
            if mask is not None:
                mask.warp.zero_()
                if history is None:
                    self._history_resets[group_name] = (mask, transition.observations[group_name].torch)
            if direct:
                return transition.observations[group_name].torch.clone()
        return super().compute_group(group_name, update_history)

    def reset(self, env_ids=None):
        ids = slice(None) if env_ids is None else env_ids
        for mask, history in self._history_resets.values():
            mask.torch[ids] = True
            if history is not None:
                history[ids] = 0.0
        return super().reset(env_ids)

    def reseed(self, seed):
        for compiled, state, _, _, _ in self._warp_groups.values():
            if compiled.streams:
                state.rng.torch.copy_(rng.streams(seed, compiled.streams, compiled.num_worlds, compiled.device))
