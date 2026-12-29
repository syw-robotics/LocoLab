"""Warp sampling and heading control for the uniform velocity commands."""

import torch
import warp as wp
from isaaclab_experimental import mdp2

from locolab.utils.mdp2.registry import _VELOCITY_COMMANDS

from ..mdp.commands.flat_patch_velocity_command import FlatPatchVelocityCommand
from ..mdp.commands.velocity_command import (
    UniformVelocityCommand,
    UniformVelocityCommandByTerrain,
)


@wp.func
def _range_row(world: int, terrain: wp.array(dtype=wp.int64)):
    if terrain.shape[0]:
        return int(terrain[world])
    return 0


@wp.func
def _draw(
    w: int,
    r: wp.uint32,
    bounds: wp.array2d(dtype=wp.vec2),
    row: int,
    zero: float,
    modes: wp.vec3,
    heading: bool,
    heading_fraction: float,
    commands: wp.array2d(dtype=float),
    targets: wp.array(dtype=float),
    track: wp.array(dtype=bool),
    standing: wp.array(dtype=bool),
):
    v = wp.vec3()
    for j in range(3):
        v[j] = wp.randf(r, bounds[row, j][0], bounds[row, j][1])
    if wp.length(wp.vec2(v[0], v[1])) <= zero:
        v[0] = 0.0
        v[1] = 0.0
    if heading:
        targets[w] = wp.randf(r, bounds[row, 3][0], bounds[row, 3][1])
        track[w] = wp.randf(r) <= heading_fraction
    mode = wp.randf(r)
    if mode < modes[0]:
        v = wp.vec3()
        track[w] = False
    elif mode < modes[1]:
        v[0] = 0.0
        v[1] = 0.0
    elif mode < modes[2]:
        v[1] = 0.0
        v[2] = 0.0
        track[w] = False
    for j in range(3):
        commands[w, j] = v[j]
    standing[w] = v[0] == 0.0 and v[1] == 0.0 and v[2] == 0.0


@wp.func
def _yaw_rate(actual: float, desired: float, gain: float, lim: wp.vec2):
    delta = desired - actual
    angle = delta - 2.0 * wp.pi * wp.floor((delta + wp.pi) / (2.0 * wp.pi))
    if angle == -wp.pi and delta > 0.0:
        angle = wp.pi
    return wp.clamp(gain * angle, lim[0], lim[1])


@wp.kernel
def _sample(
    ids: wp.array(dtype=wp.int64),
    bounds: wp.array2d(dtype=wp.vec2),
    terrain: wp.array(dtype=wp.int64),
    seed: int,
    counts: wp.array(dtype=int),
    dt: float,
    timer_range: wp.vec2,
    reset_timer: bool,
    time_left: wp.array(dtype=float),
    counter: wp.array(dtype=wp.int64),
    zero: float,
    modes: wp.vec3,
    heading: bool,
    heading_fraction: float,
    commands: wp.array2d(dtype=float),
    targets: wp.array(dtype=float),
    track: wp.array(dtype=bool),
    standing: wp.array(dtype=bool),
):
    w = ids[wp.tid()]
    if dt > 0.0:
        time_left[w] -= dt
        if time_left[w] > 0.0:
            return
    row = _range_row(int(w), terrain)
    r = wp.rand_init(seed + int(w), counts[w])
    counts[w] += 1
    if reset_timer:
        time_left[w] = wp.randf(r, timer_range[0], timer_range[1])
        counter[w] += wp.int64(1)
    _draw(int(w), r, bounds, row, zero, modes, heading, heading_fraction, commands, targets, track, standing)


@wp.kernel
def _heading(
    actual: wp.array(dtype=float),
    desired: wp.array(dtype=float),
    track: wp.array(dtype=bool),
    gain: float,
    bounds: wp.vec2,
    per_world: wp.array2d(dtype=wp.vec2),
    terrain: wp.array(dtype=wp.int64),
    cmd: wp.array2d(dtype=float),
    standing: wp.array(dtype=bool),
):
    w = wp.tid()
    if track[w]:
        lim = bounds
        if terrain.shape[0]:
            lim = wp.vec2(per_world[terrain[w], 2])
        cmd[w, 2] = _yaw_rate(actual[w], desired[w], gain, lim)
    standing[w] = cmd[w, 0] == 0.0 and cmd[w, 1] == 0.0 and cmd[w, 2] == 0.0


class _WarpVelocity:
    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._reset_seed = env._seed
        self._count = wp.zeros(self.num_envs, dtype=int, device=self.device)
        self._terrain = (
            wp.from_torch(self._terrain_type_indices)
            if hasattr(self, "_terrain_type_indices")
            else wp.empty(0, dtype=wp.int64, device=self.device)
        )
        self._bounds_key = None
        self._bounds = (
            wp.from_torch(self._command_range_table, dtype=wp.vec2)
            if self._terrain.size
            else wp.empty((0, 0), dtype=wp.vec2, device=self.device)
        )
        self._world_ids = torch.arange(self.num_envs, device=self.device)
        self._buffers = [
            wp.from_torch(t)
            for t in (self.vel_command_b, self.heading_target, self.is_heading_env, self.is_standing_env)
        ]

    def reseed(self, seed):
        self._reset_seed = seed
        self._count.zero_()

    def _resample_command(self, env_ids):
        self._issue(env_ids, 0.0, False)

    def _resample(self, env_ids):
        self._issue(env_ids, 0.0, True)

    def compute(self, dt):
        self._update_metrics()
        self._issue(self._world_ids, dt, True)
        self._update_command()

    def _issue(self, env_ids, dt, reset_timer):
        cfg = self.cfg
        if not self._terrain.size:
            r = cfg.ranges
            bounds = (r.lin_vel_x, r.lin_vel_y, r.ang_vel_z, r.heading or (0.0, 0.0))
            if self._bounds_key != bounds:
                self._bounds_key = bounds
                self._bounds = wp.array([bounds], dtype=wp.vec2, device=self.device)
        ids = self._world_ids[env_ids] if isinstance(env_ids, slice) else env_ids.to(torch.int64)
        a = cfg.rel_standing_envs
        b = a + cfg.rel_zero_lin_vel_envs
        wp.launch(
            _sample,
            len(ids),
            [
                wp.from_torch(ids),
                self._bounds,
                self._terrain,
                self._reset_seed,
                self._count,
                dt,
                wp.vec2(*cfg.resampling_time_range),
                reset_timer,
                wp.from_torch(self.time_left),
                wp.from_torch(self.command_counter),
                cfg.zero_velocity_threshold,
                wp.vec3(a, b, b + cfg.rel_only_lin_vel_x_envs),
                cfg.heading_command,
                cfg.rel_heading_envs,
                *self._buffers,
            ],
            device=self.device,
        )

    def _update_command(self):
        if self.cfg.heading_command:
            cmd, target, track, standing = self._buffers
            wp.launch(
                _heading,
                self.num_envs,
                [
                    self.robot.data.heading_w.warp,
                    target,
                    track,
                    self.cfg.heading_control_stiffness,
                    wp.vec2(*self.cfg.ranges.ang_vel_z),
                    self._bounds,
                    self._terrain,
                    cmd,
                    standing,
                ],
                device=self.device,
            )


class WarpUniformVelocityCommand(_WarpVelocity, UniformVelocityCommand):
    pass


class WarpTerrainVelocityCommand(_WarpVelocity, UniformVelocityCommandByTerrain):
    pass


@wp.func
def _resample_velocity(
    world: int,
    command: wp.array2d(dtype=float),
    bounds: wp.array2d(dtype=wp.vec2),
    terrain: wp.array(dtype=wp.int64),
    zero: float,
    modes: wp.vec3,
    heading: bool,
    heading_fraction: float,
    targets: wp.array(dtype=float),
    track: wp.array(dtype=bool),
    standing: wp.array(dtype=bool),
    length: wp.array(dtype=wp.int32),
    counter: wp.array(dtype=wp.int64),
    rng: wp.int32,
):
    counter[world] = wp.int64(1) if length[world] == 0 else counter[world] + wp.int64(1)
    row = _range_row(world, terrain)
    _draw(
        world, wp.rand_init(rng), bounds, row, zero, modes, heading, heading_fraction, command, targets, track, standing
    )


@wp.func
def _steer_velocity(
    world: int,
    command: wp.array2d(dtype=float),
    root_link_pose_w: wp.array(dtype=wp.transform),
    targets: wp.array(dtype=float),
    track: wp.array(dtype=bool),
    gain: float,
    bounds: wp.array2d(dtype=wp.vec2),
    terrain: wp.array(dtype=wp.int64),
    standing: wp.array(dtype=bool),
):
    if track[world]:
        rotation = wp.transform_get_rotation(root_link_pose_w[world])
        forward = wp.quat_rotate(rotation, wp.vec3(1.0, 0.0, 0.0))
        limit = bounds[_range_row(world, terrain), 2]
        command[world, 2] = _yaw_rate(wp.atan2(forward[1], forward[0]), targets[world], gain, limit)
    standing[world] = command[world, 0] == 0.0 and command[world, 1] == 0.0 and command[world, 2] == 0.0


def velocity_command(term):
    """Use MDP2 timers and per-world random streams with LocoLab's command modes."""
    cfg = term.cfg
    bounds = term._bounds
    if not term._terrain.size:
        r = cfg.ranges
        bounds = wp.array(
            [(r.lin_vel_x, r.lin_vel_y, r.ang_vel_z, r.heading or (0.0, 0.0))], dtype=wp.vec2, device=term.device
        )
    a = cfg.rel_standing_envs
    b = a + cfg.rel_zero_lin_vel_envs
    return mdp2.Command(
        mdp2.Term(
            warp=mdp2.Implementation(compute=_resample_velocity, update=_steer_velocity),
            shape=("worlds", 3),
            random=True,
        ),
        inputs={"root_link_pose_w": mdp2.Entity(cfg.asset_name).root_link_pose_w, "length": mdp2.episode_length},
        params={
            "counter": wp.from_torch(term.command_counter),
            "targets": wp.from_torch(term.heading_target),
            "track": wp.from_torch(term.is_heading_env),
            "standing": wp.from_torch(term.is_standing_env),
            "bounds": bounds,
            "terrain": term._terrain,
            "zero": cfg.zero_velocity_threshold,
            "modes": (a, b, b + cfg.rel_only_lin_vel_x_envs),
            "heading": cfg.heading_command,
            "heading_fraction": cfg.rel_heading_envs,
            "gain": cfg.heading_control_stiffness,
        },
        resampling_time_range=cfg.resampling_time_range,
    )


_VELOCITY_COMMANDS.update(
    (
        UniformVelocityCommand,
        UniformVelocityCommandByTerrain,
        FlatPatchVelocityCommand,
        WarpUniformVelocityCommand,
        WarpTerrainVelocityCommand,
    )
)
