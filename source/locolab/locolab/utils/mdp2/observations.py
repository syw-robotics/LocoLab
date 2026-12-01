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

from locolab.tasks.manager_based.locomotion.tracking.mdp import observations as tracking
from locolab.tasks.manager_based.locomotion.velocity.mdp import observations as velocity
from locolab.tasks.manager_based.locomotion.velocity.mdp.commands.flat_patch_velocity_command import (
    FlatPatchVelocityCommand,
)
from locolab.tasks.manager_based.locomotion.velocity.mdp.commands.velocity_command import UniformVelocityCommand

from .commands import WarpMotionCommand
from .conversion import _ids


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


@wp.func
def _height(world: int, col: int, origins: wp.array(dtype=wp.vec3), rays: wp.array2d(dtype=wp.vec3), offset: float):
    return origins[world][2] - rays[world, col][2] - offset


def _observation(env, cfg):
    fn, p = cfg.func, cfg.params
    asset = p.get("asset_cfg")
    robot = mdp2.Entity(asset.name if asset else "robot")
    inputs, params = {}, {}
    if fn in (mdp.base_lin_vel, mdp.base_ang_vel, mdp.projected_gravity):
        term = getattr(native, fn.__name__)
        inputs["root_link_pose_w"] = robot.root_link_pose_w
        if fn is mdp.projected_gravity:
            inputs["gravity_w"] = mdp2.Entity("scene").gravity_w
        else:
            inputs["root_com_vel_w"] = robot.root_com_vel_w
        return mdp2.Observation(term, inputs=inputs)
    if (
        fn in (mdp.joint_pos_rel, mdp.joint_vel_rel, mdp.joint_pos, mdp.joint_vel, mdp.joint_effort, velocity.joint_acc)
        or type(fn) is velocity.joint_pos_rel_biased
    ):
        ids = _ids(env.scene[robot.name], asset, "joint", env.device)
        params["joint_ids"] = ids
        width = len(ids)
        if type(fn) is velocity.joint_pos_rel_biased:
            kernel = _biased
            params["bias"] = wp.from_torch(fn._bias)
            inputs.update(joint_pos=robot.joint_pos, default_joint_pos=robot.default_joint_pos)
        elif fn in (mdp.joint_pos_rel, mdp.joint_vel_rel):
            key = "joint_pos" if fn is mdp.joint_pos_rel else "joint_vel"
            kernel = getattr(native, fn.__name__).warp.compute
            inputs = {key: getattr(robot, key), "default_" + key: getattr(robot, "default_" + key)}
        else:
            kernel = _joint
            inputs["values"] = getattr(robot, "applied_effort" if fn is mdp.joint_effort else fn.__name__)
    elif fn is mdp.last_action:
        key = p.get("action_name")
        act = env.action_manager.get_term(key).raw_actions if key is not None else env.action_manager.action
        kernel, width = _value, act.shape[1]
        params["values"] = wp.from_torch(act)
    elif fn is mdp.generated_commands and p.get("command_name") is not None:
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
        params.update(length=wp.from_torch(env.episode_length_buf), dt=env.step_dt, period=p["period"])
    elif fn is mdp.height_scan:
        data = env.scene[p["sensor_cfg"].name].data
        kernel, width = _height, data.ray_hits_w.shape[1]
        params.update(origins=data.pos_w.warp, rays=data.ray_hits_w.warp, offset=p.get("offset", 0.5))
    elif fn in (velocity.feet_contact_flag, velocity.feet_contact_forces):
        sensor = p["sensor_cfg"]
        ids = _ids(env.scene[sensor.name], sensor, "body", env.device)
        flag = fn is velocity.feet_contact_flag
        kernel, width = _feet, len(ids) * (1 if flag else 3)
        inputs["forces"] = mdp2.Entity(sensor.name).net_forces_w
        params.update(ids=ids, flag=flag)
    else:
        return None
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


@wp.kernel
def _append_history(
    frame: wp.array2d(dtype=float),
    fresh: wp.array(dtype=bool),
    slots: wp.array2d(dtype=int),
    history: wp.array2d(dtype=float),
):
    w, col = wp.tid()
    end = slots.shape[0] - 1
    for h in range(end):
        value = frame[w, col]
        if not fresh[w]:
            value = history[w, slots[h + 1, col]]
        history[w, slots[h, col]] = value
    history[w, slots[end, col]] = frame[w, col]


class _History:
    def __init__(self, num_envs, uses, configs, time_major, device):
        length = configs[0].history_length
        widths = [use.term.shape[1] for use in uses.values()]
        width = sum(widths)
        slots = torch.empty(length, width, dtype=torch.int32)
        offset = 0
        for size, cfg in zip(widths, configs):
            if time_major:
                indices = torch.arange(length)[:, None] * width + torch.arange(offset, offset + size)
            else:
                indices = torch.arange(offset * length, (offset + size) * length).view(length, size)
            slots[:, offset : offset + size] = indices.flip(0) if cfg.history_newest_first else indices
            offset += size
        self.slots = wp.from_torch(slots.to(device))
        self.values = torch.zeros(num_envs, length * width, device=device)
        self.fresh = torch.ones(num_envs, dtype=torch.bool, device=device)
        self.started = False

    def reset(self, ids):
        self.fresh[ids] = True
        self.values[ids] = 0.0

    def output(self, frame, append):
        if not append and self.started:
            return self.values.clone()
        out = self.values if append else torch.empty_like(self.values)
        wp.launch(
            _append_history,
            frame.shape,
            [frame, wp.from_torch(self.fresh), self.slots, wp.from_torch(out)],
            device=frame.device,
        )
        if append:
            self.started = True
            self.fresh.zero_()
            return out.clone()
        return out


class WarpObservationManager(ObservationManager):
    """Evaluate Warp observations after commands and preserve manager delay/history/modifier semantics."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._warp_groups = {}
        self.warp_terms = {}
        self._ray_sensors = {}
        self._histories = {}
        for group, names in self.active_terms.items():
            configs = self._group_obs_term_cfgs[group]
            uses = {name: use for name, cfg in zip(names, configs) if (use := _observation(env, cfg)) is not None}
            self.warp_terms[group] = tuple(uses)
            self._ray_sensors[group] = tuple(
                {env.scene[c.params["sensor_cfg"].name] for c in configs if c.func is mdp.height_scan}
            )
            if not uses:
                continue
            direct = (
                len(uses) == len(names) and self._group_obs_concatenate[group] and all(_simple(cfg) for cfg in configs)
            )
            lengths = {cfg.history_length for cfg in configs}
            direct = (
                direct
                and len(lengths) == 1
                and (not configs[0].history_length or all(c.flatten_history_dim for c in configs))
            )
            if direct and configs[0].history_length:
                self._histories[group] = _History(
                    env.num_envs, uses, configs, self._group_obs_time_major[group], env.device
                )
            if direct:
                for name, cfg in zip(names, configs):
                    uses[name].clip = cfg.clip
                    uses[name].scale = float(cfg.scale) if cfg.scale is not None else None
                    if cfg.noise is not None:
                        uses[name].noise = mdp2.UniformNoise(float(cfg.noise.n_min), float(cfg.noise.n_max))
            builder = mdp2.MDPBuilder(env.scene_data.schema)
            builder.add_task(mdp2.TaskCfg(observations={group: mdp2.ObservationGroup(uses, concatenate=direct)}))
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
            # Reuse Isaac Lab's CUDA graphs for the fixed buffers. Only noise needs the RNG advance in evaluate.
            if env.cfg.capture:
                captured = mdp2.CapturedMDP(compiled, state, transition, env.actions, env._all_envs)
                run = captured.evaluate if compiled.streams else captured.observe
            elif compiled.streams:
                run = functools.partial(mdp2.evaluate, compiled, state, transition)
            else:
                run = functools.partial(mdp2.observe, compiled, state, transition.observations, env._all_envs)
            self._warp_groups[group] = (compiled, state, transition, run, direct)

    def compute_group(self, group_name, update_history=False):
        if group_name in self._warp_groups:
            # A reset invalidates the ray caster after the last physics update.
            for sensor in self._ray_sensors[group_name]:
                _ = sensor.data
            _, _, transition, run, direct = self._warp_groups[group_name]
            run()
            if direct:
                frame = transition.observations[group_name]
                if group_name in self._histories:
                    return self._histories[group_name].output(frame.warp, update_history)
                return frame.torch.clone()
        return super().compute_group(group_name, update_history)

    def reset(self, env_ids=None):
        ids = slice(None) if env_ids is None else env_ids
        for history in self._histories.values():
            history.reset(ids)
        return super().reset(env_ids)

    def reseed(self, seed):
        for compiled, state, _, _, _ in self._warp_groups.values():
            if compiled.streams:
                state.rng.torch.copy_(rng.streams(seed, compiled.streams, compiled.num_worlds, compiled.device))
