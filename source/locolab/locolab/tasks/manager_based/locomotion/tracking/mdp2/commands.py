"""Warp computations for manager-authored motion commands, including indexed resets."""

import torch
import warp as wp
from isaaclab_experimental import mdp2

from isaaclab.managers import CommandTerm
from isaaclab.utils.warp import ProxyArray
from isaaclab.utils.warp.math import yaw_quat

from ..mdp.commands import MotionCommand


@wp.kernel
def _gather(
    frames: wp.array(dtype=wp.int64),
    offsets: wp.array(dtype=int),
    starts: wp.array(dtype=wp.int64),
    clip: wp.array(dtype=wp.int64),
    ends: wp.array(dtype=wp.int64),
    source: wp.array2d(dtype=float),
    start_col: int,
    width: int,
    out: wp.array2d(dtype=float),
):
    w, n, j = wp.tid()
    frame = frames[w]
    f = wp.clamp(frame + wp.int64(offsets[n]), starts[clip[frame]], ends[frame] - wp.int64(1))
    out[w, n * width + start_col + j] = source[f, j]


@wp.kernel
def _align(
    frames: wp.array(dtype=wp.int64),
    pos: wp.array2d(dtype=wp.vec3),
    quat: wp.array2d(dtype=wp.quat),
    pose: wp.array2d(dtype=wp.transform),
    origins: wp.array(dtype=wp.vec3),
    anchor: int,
    ref_anchor: int,
    aligned_pos: wp.array2d(dtype=wp.vec3),
    aligned_quat: wp.array2d(dtype=wp.quat),
):
    w, j = wp.tid()
    f = frames[w]
    base = pose[w, anchor]
    ref_pos = pos[f, ref_anchor]
    actual = wp.transform_get_translation(base)
    origin = wp.vec3(actual[0], actual[1], ref_pos[2] + origins[w][2])
    rotation = yaw_quat(wp.transform_get_rotation(base) * wp.quat_inverse(quat[f, ref_anchor]))
    aligned_pos[w, j] = origin + wp.quat_rotate(rotation, pos[f, j] - ref_pos)
    aligned_quat[w, j] = rotation * quat[f, j]


@wp.kernel
def _advance(frames: wp.array(dtype=wp.int64), ends: wp.array(dtype=wp.int64), wraps: wp.array(dtype=bool)):
    w = wp.tid()
    f = frames[w] + wp.int64(1)
    wraps[w] = f >= ends[frames[w]]
    if not wraps[w]:
        frames[w] = f


@wp.kernel
def _smooth(failures: wp.array(dtype=float), recent: wp.array(dtype=float), alpha: float):
    i = wp.tid()
    failures[i] = alpha * recent[i] + (1.0 - alpha) * failures[i]
    recent[i] = 0.0


@wp.kernel
def _root_reset(
    ids: wp.array(dtype=wp.int64),
    mask: wp.array(dtype=bool),
    seeds: wp.array(dtype=int),
    frames: wp.array(dtype=wp.int64),
    pos: wp.array(dtype=wp.vec3),
    quat: wp.array(dtype=wp.quat),
    lin: wp.array(dtype=wp.vec3),
    ang: wp.array(dtype=wp.vec3),
    origins: wp.array(dtype=wp.vec3),
    ranges: wp.array(dtype=wp.vec2),
    seed: int,
    count: wp.array(dtype=int),
    perturb: bool,
    pose: wp.array(dtype=wp.transform),
    vel: wp.array(dtype=wp.spatial_vector),
):
    i = wp.tid()
    if mask and not mask[i]:
        return
    w = wp.int64(i)
    if ids:
        w = ids[i]
    f = frames[w]
    p, q, v, a = pos[f] + origins[w], wp.quat(quat[f]), wp.vec3(lin[f]), wp.vec3(ang[f])
    if perturb:
        if seeds:
            rng = wp.rand_init(seeds[w], 2)
        else:
            rng = wp.rand_init(seed + int(w), count[w])
        angles = wp.vec3()
        for k in range(3):
            p[k] += wp.randf(rng, ranges[k][0], ranges[k][1])
            angles[k] = wp.randf(rng, ranges[k + 3][0], ranges[k + 3][1])
            v[k] += wp.randf(rng, ranges[k + 6][0], ranges[k + 6][1])
            a[k] += wp.randf(rng, ranges[k + 9][0], ranges[k + 9][1])
        q = wp.quat_rpy(angles[0], angles[1], angles[2]) * q
    pose[i] = wp.transform(p, q)
    vel[i] = wp.spatial_vector(v, a)


@wp.kernel
def _joint_reset(
    ids: wp.array(dtype=wp.int64),
    mask: wp.array(dtype=bool),
    seeds: wp.array(dtype=int),
    frames: wp.array(dtype=wp.int64),
    joints: wp.array(dtype=wp.int64),
    pos: wp.array2d(dtype=float),
    vel: wp.array2d(dtype=float),
    limits: wp.array2d(dtype=wp.vec2),
    seed: int,
    count: wp.array(dtype=int),
    lo: float,
    hi: float,
    perturb: bool,
    out_q: wp.array2d(dtype=float),
    out_qd: wp.array2d(dtype=float),
):
    i, j = wp.tid()
    if mask and not mask[i]:
        return
    w = wp.int64(i)
    if ids:
        w = ids[i]
    q = pos[frames[w], j]
    if perturb:
        if seeds:
            rng = wp.rand_init(seeds[w], 3 + j)
        else:
            rng = wp.rand_init(seed + int(w), count[w] * joints.shape[0] + j)
        q += wp.randf(rng, lo, hi)
    bounds = limits[w, joints[j]]
    out_j = j
    if mask:
        out_j = int(joints[j])
    out_q[i, out_j] = wp.clamp(q, bounds[0], bounds[1])
    out_qd[i, out_j] = vel[frames[w], j]


@wp.kernel
def _failed(
    ids: wp.array(dtype=int),
    done: wp.array(dtype=bool),
    frames: wp.array(dtype=wp.int64),
    frame_bins: wp.array(dtype=wp.int64),
    counts: wp.array(dtype=float),
):
    w = ids[wp.tid()]
    if done[w]:
        wp.atomic_add(counts, int(frame_bins[frames[w]]), 1.0)


@wp.kernel
def _bin_weights(
    failures: wp.array(dtype=float),
    uniform: float,
    neighbors: wp.array2d(dtype=wp.int64),
    kernel: wp.array(dtype=float),
    weights: wp.array(dtype=float),
):
    i = wp.tid()
    weight = float(0)
    for k in range(kernel.shape[0]):
        weight += (failures[neighbors[i, k]] + uniform) * kernel[k]
    weights[i] = weight


@wp.func
def _draw_frame(
    r: wp.uint32,
    starts: wp.array(dtype=wp.int64),
    ends: wp.array(dtype=wp.int64),
    cdf: wp.array(dtype=float),
    nframes: int,
    adaptive: bool,
):
    start, end = wp.int64(0), wp.int64(nframes)
    if adaptive:
        last = cdf.shape[0] - 1
        b = wp.min(wp.lower_bound(cdf, wp.randf(r) * cdf[last]), last)
        start, end = wp.int64(starts[b]), wp.int64(ends[b])
    return start + wp.int64(wp.randi(r, 0, int(end - start)))


@wp.kernel
def _sample_frame(
    ids: wp.array(dtype=int),
    frames: wp.array(dtype=wp.int64),
    seed: int,
    count: wp.array(dtype=int),
    starts: wp.array(dtype=wp.int64),
    ends: wp.array(dtype=wp.int64),
    cdf: wp.array(dtype=float),
    nframes: int,
    adaptive: bool,
):
    w = ids[wp.tid()]
    r = wp.rand_init(seed ^ 0x51ED, int(w))
    frames[w] = _draw_frame(wp.rand_init(int(r), count[w]), starts, ends, cdf, nframes, adaptive)


@wp.func
def _request_motion(
    world: int,
    command: wp.array2d(dtype=float),
    length: wp.array(dtype=int),
    timed: wp.array(dtype=bool),
    counter: wp.array(dtype=wp.int64),
):
    # A timer fires during evaluation. Defer the teleport until after the outgoing final observation.
    timed[world] = length[world] != 0
    counter[world] = counter[world] + wp.int64(1) if timed[world] else wp.int64(1)


@wp.kernel
def _step_motion(
    reset: wp.array(dtype=bool),
    timed: wp.array(dtype=bool),
    terminated: wp.array(dtype=bool),
    frames: wp.array(dtype=wp.int64),
    ends: wp.array(dtype=wp.int64),
    frame_bin: wp.array(dtype=wp.int64),
    recent: wp.array(dtype=float),
    starts: wp.array(dtype=wp.int64),
    stops: wp.array(dtype=wp.int64),
    cdf: wp.array(dtype=float),
    adaptive: bool,
    clips: wp.array(dtype=wp.int64),
    next_clip: wp.array(dtype=wp.int64),
    rng: wp.array(dtype=int),
    writes: wp.array(dtype=bool),
    spawn: wp.array(dtype=wp.int64),
):
    w = wp.tid()
    f = frames[w]
    if terminated and adaptive and terminated[w]:
        wp.atomic_add(recent, int(frame_bin[f]), 1.0)
    sample = reset[w] or timed[w]
    timed[w] = False
    writes[w] = sample
    # Manager order: resample on reset, advance once on control steps, then handle a possible wrap.
    for k in range(2):
        if sample:
            if next_clip:
                f = clips[next_clip[w]]
                next_clip[w] = (next_clip[w] + wp.int64(1)) % wp.int64(clips.shape[0])
            else:
                f = _draw_frame(wp.rand_init(rng[w], k), starts, stops, cdf, ends.shape[0], adaptive)
            spawn[w] = f
        if k == 1 or not terminated:
            break
        if f + wp.int64(1) < ends[f]:
            f += wp.int64(1)
            break
        sample = True
        writes[w] = True
    frames[w] = f


class WarpMotionCommand(MotionCommand):
    """Keep the motion manager API and share one clip and frame cursor with MDP2 terms."""

    def __init__(self, cfg, env):
        # TorchScript can change the angular-velocity calculation after its first invocation.
        # Build identical reference trajectories for eager runs and CUDA graph verification.
        with torch.jit.optimized_execution(False):
            super().__init__(cfg, env)
        self._frames_wp = wp.from_torch(self.time_steps)
        self._origins_wp = wp.from_torch(env.scene.env_origins, dtype=wp.vec3)
        self._offsets_wp = wp.array(cfg.command_frame_offsets, dtype=int, device=self.device)
        self._clip_starts = wp.from_torch(self.motion.clip_starts)
        self._frame_clip = wp.from_torch(self.motion.frame_clip)
        self._frame_end = wp.from_torch(self.motion.frame_end)
        self._ref_positions = wp.from_torch(self.motion.body_pos_w, dtype=wp.vec3)
        self._ref_rotations = wp.from_torch(self.motion.body_quat_w, dtype=wp.quat)
        self._aligned_positions = wp.from_torch(self.body_pos_relative_w, dtype=wp.vec3)
        self._aligned_rotations = wp.from_torch(self.body_quat_relative_w, dtype=wp.quat)
        self._sources_wp = [wp.from_torch(t) for t in self.command_sources]
        self._wraps = torch.empty_like(self.time_steps, dtype=torch.bool)
        self._reset_seed = env._seed
        self._weights = wp.empty(self.bin_count, dtype=float, device=self.device)
        self._cdf = wp.empty_like(self._weights)
        self._count = wp.zeros(self.num_envs, dtype=int, device=self.device)
        keys = ("x", "y", "z", "roll", "pitch", "yaw")
        self._ranges = wp.array(
            [ranges.get(k, (0.0, 0.0)) for ranges in (cfg.pose_range, cfg.velocity_range) for k in keys],
            dtype=wp.vec2,
            device=self.device,
        )

    def reseed(self, seed):
        self._reset_seed = seed
        self._count.zero_()

    def gather(self, out):
        start = 0
        for source in self._sources_wp:
            wp.launch(
                _gather,
                (self.num_envs, len(self.cfg.command_frame_offsets), source.shape[1]),
                [
                    self._frames_wp,
                    self._offsets_wp,
                    self._clip_starts,
                    self._frame_clip,
                    self._frame_end,
                    source,
                    start,
                    self.command_dim // len(self.cfg.command_frame_offsets),
                    out,
                ],
                device=self.device,
            )
            start += source.shape[1]

    def mdp2_command_observation(self):
        return mdp2.Observation(mdp2.Term(warp=self.gather, shape=("worlds", self.command_dim)))

    @property
    def command(self):
        result = torch.empty((self.num_envs, self.command_dim), device=self.device)
        self.gather(wp.from_torch(result))
        return result

    def update_relative_body_poses(self):
        wp.launch(
            _align,
            (self.num_envs, self.num_bodies),
            [
                self._frames_wp,
                self._ref_positions,
                self._ref_rotations,
                self.robot.data.body_link_pose_w.warp,
                self._origins_wp,
                self.robot_anchor_body_index,
                self.motion_anchor_body_index,
                self._aligned_positions,
                self._aligned_rotations,
            ],
            device=self.device,
        )

    def _update_command(self):
        wp.launch(
            _advance, self.num_envs, [self._frames_wp, self._frame_end, wp.from_torch(self._wraps)], device=self.device
        )
        ids = self._wraps.nonzero().flatten()
        if ids.numel():
            self._resample_command(ids)
        else:
            self.update_relative_body_poses()
        self._smooth_failures()

    def _smooth_failures(self):
        if self.cfg.sampling_mode == "adaptive":
            wp.launch(
                _smooth,
                self.bin_count,
                [
                    wp.from_torch(self.bin_failed_count),
                    wp.from_torch(self._current_bin_failed),
                    self.cfg.adaptive_alpha,
                ],
                device=self.device,
            )

    def reset(self, env_ids=None):
        if self.cfg.sampling_mode == "adaptive":
            ids = self._as_env_ids(slice(None) if env_ids is None else env_ids)
            wp.launch(
                _failed,
                len(ids),
                [
                    wp.from_torch(ids),
                    wp.from_torch(self._env.termination_manager.terminated),
                    self._frames_wp,
                    wp.from_torch(self.frame_bin),
                    wp.from_torch(self._current_bin_failed),
                ],
                device=self.device,
            )
        return CommandTerm.reset(self, env_ids)

    def _sampling_cdf(self):
        if self.cfg.sampling_mode == "adaptive":
            wp.launch(
                _bin_weights,
                self.bin_count,
                [
                    wp.from_torch(self.bin_failed_count),
                    self.cfg.adaptive_uniform_ratio / self.bin_count,
                    wp.from_torch(self.bin_neighbors),
                    wp.from_torch(self.kernel),
                    self._weights,
                ],
                device=self.device,
            )
            wp.utils.array_scan(self._weights, self._cdf, inclusive=True)

    def _sample_frames(self, ids, adaptive):
        self._sampling_cdf()
        wp.launch(
            _sample_frame,
            len(ids),
            [
                wp.from_torch(ids),
                self._frames_wp,
                self._reset_seed,
                self._count,
                wp.from_torch(self.bin_starts),
                wp.from_torch(self.bin_ends),
                self._cdf,
                self.motion.time_step_total,
                adaptive,
            ],
            device=self.device,
        )
        if self.cfg.compute_command_metrics_every_step:
            self._update_sampling_metrics()

    def _adaptive_sampling(self, env_ids):
        self._sample_frames(env_ids, True)

    def _uniform_sampling(self, env_ids):
        self._sample_frames(env_ids, False)

    def _write_reference_state(self, env_ids, perturb):
        ids = wp.from_torch(env_ids.to(torch.int64))
        n = len(env_ids)
        pose = wp.empty(n, dtype=wp.transform, device=self.device)
        vel = wp.empty(n, dtype=wp.spatial_vector, device=self.device)
        q = wp.empty((n, len(self._joint_ids)), dtype=float, device=self.device)
        qd = wp.empty_like(q)
        self._reference_values(self._frames_wp, pose, vel, q, qd, ids=ids, perturb=perturb)
        wp.to_torch(self._count)[env_ids] += 1
        self.robot.write_root_pose_to_sim_index(root_pose=wp.to_torch(pose), env_ids=env_ids, skip_forward=True)
        self.robot.write_root_velocity_to_sim_index(root_velocity=wp.to_torch(vel), env_ids=env_ids, skip_forward=True)
        self.robot.write_joint_position_to_sim_index(
            position=wp.to_torch(q), joint_ids=self._joint_ids, env_ids=env_ids, skip_forward=False
        )
        self.robot.write_joint_velocity_to_sim_index(
            velocity=wp.to_torch(qd), joint_ids=self._joint_ids, env_ids=env_ids, skip_forward=False
        )

    def _reference_values(self, frames, pose, vel, q, qd, *, ids=None, mask=None, rng=None, perturb=True):
        """Fill compact manager rows or write masked MDP2 scene fields in solver joint order."""
        m = self.motion
        seed = self._reset_seed
        wp.launch(
            _root_reset,
            pose.shape[0],
            [
                ids,
                mask,
                rng,
                frames,
                wp.from_torch(m.root_pos, dtype=wp.vec3),
                wp.from_torch(m.root_quat, dtype=wp.quat),
                wp.from_torch(m.root_lin_vel, dtype=wp.vec3),
                wp.from_torch(m.root_ang_vel, dtype=wp.vec3),
                self._origins_wp,
                self._ranges,
                seed,
                self._count,
                perturb,
                pose,
                vel,
            ],
            device=self.device,
        )
        wp.launch(
            _joint_reset,
            (q.shape[0], len(self._joint_ids)),
            [
                ids,
                mask,
                rng,
                frames,
                wp.from_torch(self.joint_ids),
                wp.from_torch(m.joint_pos),
                wp.from_torch(m.joint_vel),
                self.robot.data.soft_joint_pos_limits.warp,
                seed + 1,
                self._count,
                *self.cfg.joint_position_range,
                perturb,
                q,
                qd,
            ],
            device=self.device,
        )

    def native_terms(self):
        """Pair the MDP2 command timer with a reset event that can also teleport at clip boundaries."""
        self.writes = ProxyArray(wp.from_torch(self._wraps))
        self._spawn = wp.empty_like(self._frames_wp)
        self._timed = wp.zeros(self.num_envs, dtype=bool, device=self.device)
        self._next_clip = None
        if self.cfg.sampling_mode == "start":
            self._next_clip = wp.from_torch(
                torch.arange(self.num_envs, device=self.device) % len(self.motion.motion_files)
            )
        command = mdp2.Command(
            mdp2.Term(warp=_request_motion, shape=("worlds", self.command_dim)),
            inputs={"length": mdp2.episode_length},
            params={"timed": self._timed, "counter": wp.from_torch(self.command_counter)},
            resampling_time_range=self.cfg.resampling_time_range,
        )
        robot = mdp2.Entity(self.cfg.asset_name)
        event = mdp2.Event(
            mdp2.Term(warp=self._reset_motion, random=True),
            outputs={
                key: getattr(robot, key) for key in ("root_link_pose_w", "root_com_vel_w", "joint_pos", "joint_vel")
            },
        )
        return command, event

    def _reset_motion(self, mask, rng, root_link_pose_w, root_com_vel_w, joint_pos, joint_vel):
        stepping = mask is self._env._resets.warp
        self._sampling_cdf()
        wp.launch(
            _step_motion,
            self.num_envs,
            [
                mask,
                self._timed,
                self._env.transition.terminated.warp if stepping else None,
                self._frames_wp,
                self._frame_end,
                wp.from_torch(self.frame_bin),
                wp.from_torch(self._current_bin_failed),
                wp.from_torch(self.bin_starts),
                wp.from_torch(self.bin_ends),
                self._cdf,
                self.cfg.sampling_mode == "adaptive",
                self._clip_starts,
                self._next_clip,
                rng,
                self.writes.warp,
                self._spawn,
            ],
            device=self.device,
        )
        self._reference_values(
            self._spawn, root_link_pose_w, root_com_vel_w, joint_pos, joint_vel, mask=self.writes.warp, rng=rng
        )
        if stepping:
            self._smooth_failures()
