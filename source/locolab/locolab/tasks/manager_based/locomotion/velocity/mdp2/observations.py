"""Velocity observations with joint selections, contact sensors and terrain scans."""

import warp as wp
from isaaclab_experimental import mdp2

from locolab.utils.mdp2.conversion import _ids
from locolab.utils.mdp2.mdp.observations import _BINDERS, _SCAN_TERMS, _bind_joint, _vector
from locolab.utils.terrains.ceiling import clearance

from ..mdp import observations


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
def _feet(world: int, col: int, forces: wp.array2d(dtype=wp.vec3), ids: wp.array(dtype=int), flag: bool):
    if flag:
        f = forces[world, ids[col]]
        return wp.where(wp.max(f[0], wp.max(f[1], f[2])) > 1.0, 0.5, -0.5)
    return forces[world, ids[col // 3]][col % 3]


@wp.func
def _phase(world: int, col: int, length: wp.array(dtype=wp.int32), dt: float, period: float):
    angle = (float(length[world]) * dt % period) / period * 2.0 * wp.pi
    return wp.where(col == 0, wp.sin(angle), wp.cos(angle))


def _bind_biased_position(env, cfg, _shape):
    asset = cfg.params.get("asset_cfg")
    robot = mdp2.Entity(asset.name if asset else "robot")
    ids = _ids(env.scene[robot.name], asset, "joint", env.device)
    return _vector(
        _biased,
        len(ids),
        inputs={"joint_pos": robot.joint_pos, "default_joint_pos": robot.default_joint_pos},
        joint_ids=ids,
        bias=wp.from_torch(cfg.func._bias),
    )


def _bind_phase(env, cfg, _shape):
    params = {"dt": env.step_dt, "period": cfg.params["period"]}
    if env.native_execution:
        return _vector(_phase, 2, inputs={"length": mdp2.episode_length}, **params)
    return _vector(_phase, 2, length=wp.from_torch(env.episode_length_buf), **params)


def _bind_clearance(env, cfg, shape):
    scanner = mdp2.Entity(cfg.params["sensor_cfg"].name)
    grid = getattr(env.scene.terrain, "ceiling_map", None)
    heights, x0, y0 = grid if grid is not None else (wp.empty((0, 0), dtype=float, device=env.device), 0, 0)
    return _vector(
        clearance,
        shape[0],
        inputs={"ray_hits_w": scanner.ray_hits_w},
        heights=heights,
        x0=x0,
        y0=y0,
        max_clearance=cfg.params.get("max_clearance", 2.0),
    )


def _bind_feet(env, cfg, _shape):
    sensor = cfg.params["sensor_cfg"]
    ids = _ids(env.scene[sensor.name], sensor, "body", env.device)
    flag = cfg.func is observations.feet_contact_flag
    forces = mdp2.Entity(sensor.name).net_forces_w
    return _vector(_feet, len(ids) * (1 if flag else 3), inputs={"forces": forces}, ids=ids, flag=flag)


_BINDERS.update(
    {
        observations.joint_acc: _bind_joint,
        observations.joint_pos_rel_biased: _bind_biased_position,
        observations.ceiling_clearance: _bind_clearance,
        observations.gait_phase: _bind_phase,
        observations.feet_contact_flag: _bind_feet,
        observations.feet_contact_forces: _bind_feet,
    }
)
_SCAN_TERMS.append(observations.ceiling_clearance)
