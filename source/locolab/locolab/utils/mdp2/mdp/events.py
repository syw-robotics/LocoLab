"""Convert events for the native task or let the event manager schedule individual MDP2 events."""

import copy
from dataclasses import replace

import warp as wp
from isaaclab_experimental import mdp2
from isaaclab_experimental.mdp2 import mdp as native
from isaaclab_experimental.mdp2 import rng

from isaaclab.envs import mdp
from isaaclab.utils.warp import ProxyArray

from locolab.tasks.manager_based.locomotion.velocity.mdp import events
from locolab.tasks.manager_based.locomotion.velocity.mdp2.events import randomize_encoder_bias

from ..backend import UnsupportedNativeTerm
from ..conversion import _ids
from .randomization import model_event

_AXES = ("x", "y", "z", "roll", "pitch", "yaw")
_VelocityRange = wp.types.matrix(shape=(6, 2), dtype=wp.float32)
_push_velocity = native.push_by_setting_velocity.warp.compute


def _ranges(bounds):
    return tuple(tuple(bounds.get(axis, (0.0, 0.0))) for axis in _AXES)


@wp.func
def _push(
    world: int, root_com_vel_w: wp.array(dtype=wp.spatial_vector), limits: wp.array(dtype=_VelocityRange), rng: wp.int32
):
    _push_velocity(world, root_com_vel_w, limits[0], rng)


@wp.func
def _reset_articulation(
    world: int,
    root_link_pose_w: wp.array(dtype=wp.transform),
    root_com_vel_w: wp.array(dtype=wp.spatial_vector),
    joint_pos: wp.array2d(dtype=float),
    joint_vel: wp.array2d(dtype=float),
    default_root_pose: wp.array(dtype=wp.transform),
    default_root_vel: wp.array(dtype=wp.spatial_vector),
    default_joint_pos: wp.array2d(dtype=float),
    default_joint_vel: wp.array2d(dtype=float),
    env_origins: wp.array(dtype=wp.vec3),
):
    pose = default_root_pose[world]
    root_link_pose_w[world] = wp.transform(
        wp.transform_get_translation(pose) + env_origins[world], wp.transform_get_rotation(pose)
    )
    root_com_vel_w[world] = default_root_vel[world]
    for j in range(joint_pos.shape[1]):
        joint_pos[world, j] = default_joint_pos[world, j]
        joint_vel[world, j] = default_joint_vel[world, j]


def _event(env, cfg):
    p = cfg.params
    asset = p.get("asset_cfg")
    robot = mdp2.Entity(asset.name if asset else "robot")
    if cfg.func is mdp.reset_scene_to_default:
        scene = env.scene
        if (
            len(scene.articulations) != 1
            or scene.rigid_objects
            or scene.cable_objects
            or scene.deformable_objects
            or p.get("reset_joint_targets")
        ):
            return None
        robot = mdp2.Entity(next(iter(scene.articulations)))
        inputs = {
            key: getattr(robot, key)
            for key in ("default_root_pose", "default_root_vel", "default_joint_pos", "default_joint_vel")
        }
        inputs["env_origins"] = mdp2.Entity("scene").env_origins
        return mdp2.Event(
            mdp2.Term(warp=_reset_articulation),
            inputs=inputs,
            outputs={
                key: getattr(robot, key) for key in ("root_link_pose_w", "root_com_vel_w", "joint_pos", "joint_vel")
            },
        )
    if cfg.func is events.randomize_encoder_bias:
        return randomize_encoder_bias(env, robot, p)
    if cfg.func in (mdp.reset_joints_by_scale, mdp.reset_joints_by_offset):
        mode = "scale" if cfg.func is mdp.reset_joints_by_scale else "offset"
        return mdp2.Event(
            native.reset_joints,
            inputs={
                n: getattr(robot, n)
                for n in ("default_joint_pos", "default_joint_vel", "soft_joint_pos_limits", "soft_joint_vel_limits")
            },
            outputs={"joint_pos": robot.joint_pos, "joint_vel": robot.joint_vel},
            params={
                "joint_ids": _ids(env.scene[robot.name], asset, "joint", env.device),
                mode: (p["position_range"], p["velocity_range"]),
            },
        )
    if type(cfg.func) is mdp.reset_root_state_uniform or cfg.func in (
        events.push_by_setting_velocity,
        mdp.push_by_setting_velocity,
    ):
        if p.get("debug_vis"):
            return None
        params = {field: _ranges(p[field]) for field in ("velocity_range", "pose_range") if field in p}
        if type(cfg.func) is mdp.reset_root_state_uniform:
            return mdp2.Event(
                native.reset_root_state_uniform,
                inputs={
                    "default_root_pose": robot.default_root_pose,
                    "default_root_vel": robot.default_root_vel,
                    "env_origins": mdp2.Entity("scene").env_origins,
                },
                outputs={"root_link_pose_w": robot.root_link_pose_w, "root_com_vel_w": robot.root_com_vel_w},
                params=params,
            )
        limits = wp.array([params["velocity_range"]], dtype=_VelocityRange, device=env.device)
        return mdp2.Event(
            mdp2.Term(warp=_push, random=True),
            outputs={"root_com_vel_w": robot.root_com_vel_w},
            params={"limits": limits},
        )
    return model_event(env, cfg)


def bind_native_events(env, task):
    """Append events in manager order. The host schedules the global assistive force."""
    manager = env.event_manager
    assist = None
    for mode, names in manager.active_terms.items():
        for name in names:
            if name in task.events:
                raise ValueError(f"Event {name!r} conflicts with a native curriculum.")
            cfg = manager.get_term_cfg(name)
            if (
                mode == "interval"
                and type(cfg.func) is events.apply_assistive_force
                and cfg.is_global_time
                and cfg.interval_range_s[0] == cfg.interval_range_s[1]
                and assist is None
            ):
                assist = cfg
                continue
            event = _event(env, cfg)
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
            task.events[name] = replace(
                event, mode=mdp2.EventMode[mode.upper()], interval_range_s=cfg.interval_range_s
            )
    return assist


class BoundEvent:
    """The event manager chooses the worlds; MDP2 applies and commits just that mask."""

    def __init__(self, env, name, event):
        self.push_limits = event.params.get("limits") if getattr(event.term.warp, "compute", None) is _push else None
        self._previous_limits = None
        builder = mdp2.MDPBuilder(env.scene_data.schema)
        builder.add_task(mdp2.TaskCfg(events={name: event}))
        self.mdp = builder.finalize(device=env.device, backend=mdp2.Backend.WARP)
        self.state = self.mdp.state(env.scene_data, seed=env._seed)
        self.mask = ProxyArray(wp.zeros(env.num_envs, dtype=bool, device=env.device))

    def seed(self, seed):
        self.state.rng.torch.copy_(rng.streams(seed, self.mdp.streams, self.mdp.num_worlds, self.mdp.device))

    def __call__(self, env, env_ids, **params):
        if self.push_limits is not None:
            # The G1 curriculum changes the same event config between episodes.
            limits = _ranges(params["velocity_range"])
            if limits != self._previous_limits:
                self.push_limits.assign([limits])
                self._previous_limits = limits
        mask = self.mask
        if env_ids is None or isinstance(env_ids, slice) and env_ids == slice(None):
            mask = env._all_envs
        else:
            mask.warp.zero_()
            mask.torch[env_ids] = True
        mdp2.reset(self.mdp, self.state, mask)
        if self.mdp.final_reset_writes:
            env.scene_data.commit(mask.warp, self.mdp.final_reset_writes)


def bind_compat_events(env):
    bound = []
    for names in env.event_manager.active_terms.values():
        for name in names:
            cfg = env.event_manager.get_term_cfg(name)
            event = _event(env, cfg)
            if event is not None:
                cfg = copy.copy(cfg)
                cfg.func = BoundEvent(env, name, event)
                env.event_manager.set_term_cfg(name, cfg)
                bound.append(cfg.func)
    return bound
