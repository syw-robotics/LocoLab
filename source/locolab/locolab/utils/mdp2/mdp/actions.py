"""Bind the joint position and velocity actions used by locomotion and reference tracking."""

import torch
import warp as wp
from isaaclab_experimental import mdp2

from isaaclab.envs.mdp.actions.joint_actions import JointPositionAction, JointVelocityAction

from locolab.tasks.manager_based.locomotion.tracking.mdp.actions import TrackingJointPositionAction
from locolab.tasks.manager_based.locomotion.velocity.mdp.actions.delayed_actions import (
    DelayedAction,
    EncoderBiasJointPositionAction,
)


@wp.kernel
def _joint_targets(
    mask: wp.array(dtype=bool),
    action: wp.array2d(dtype=float),
    target: wp.array2d(dtype=float),
    raw: wp.array2d(dtype=float),
    processed: wp.array2d(dtype=float),
    ids: wp.array(dtype=int),
    scale: wp.array2d(dtype=float),
    offset: wp.array2d(dtype=float),
    clip: wp.array2d(dtype=wp.vec2),
    bias: wp.array2d(dtype=float),
    frames: wp.array(dtype=wp.int64),
    reference: wp.array2d(dtype=float),
    delay: wp.array(dtype=wp.int64),
    history: wp.array3d(dtype=float),
):
    world, j = wp.tid()
    if mask and not mask[world]:
        return
    joint = ids[j]
    a = action[world, j]
    raw[world, j] = a
    base = offset[world, j]
    if reference.shape[0] > 0:
        base = reference[frames[world], j]
    value = a * scale[world, j] + base
    if clip.shape[0] > 0:
        limits = clip[world, j]
        value = wp.clamp(value, limits[0], limits[1])
    processed[world, j] = value
    if history.shape[0] > 0:
        for h in range(history.shape[1] - 1):
            idx = history.shape[1] - 1 - h
            history[world, idx, j] = history[world, idx - 1, j]
        history[world, 0, j] = value
        value = history[world, delay[world], j]
    if bias.shape[0] > 0:
        value -= bias[world, joint]
    target[world, joint] = value


def _joint_action(
    mask, action, target, raw, processed, ids, scale, offset, clip, bias, frames, reference, delay, history
):
    # Parallelize the joints as well as the worlds. Only the delay line within each joint is serial.
    args = [mask, action, target, raw, processed, ids, scale, offset, clip, bias, frames, reference, delay, history]
    wp.launch(_joint_targets, dim=action.shape, inputs=args, device=action.device)


@wp.func
def _delay_rng(world: int, seed: int, count: wp.array(dtype=int)):
    offset = world + count[world] * count.shape[0]
    count[world] += 1
    return wp.rand_init(seed ^ 0x3A51, offset)


@wp.kernel
def _reset_delay(
    ids: wp.array(dtype=int),
    seed: int,
    count: wp.array(dtype=int),
    low: int,
    high: int,
    processed: wp.array2d(dtype=float),
    delay: wp.array(dtype=wp.int64),
    history: wp.array3d(dtype=float),
):
    w = ids[wp.tid()]
    delay[w] = wp.int64(wp.randi(_delay_rng(w, seed, count), low, high + 1))
    for h in range(history.shape[1]):
        for j in range(history.shape[2]):
            history[w, h, j] = processed[w, j]


class WarpDelayedAction(DelayedAction):
    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._reset_seed = env._seed
        self._count = wp.zeros(self.num_envs, dtype=int, device=self.device)
        self._worlds = torch.arange(self.num_envs, device=self.device, dtype=torch.int32)

    def reset(self, env_ids=None):
        self._term.reset(env_ids)
        ids = (
            self._worlds if env_ids is None else self._worlds[env_ids] if isinstance(env_ids, slice) else env_ids.int()
        )
        wp.launch(
            _reset_delay,
            len(ids),
            [
                wp.from_torch(ids),
                self._reset_seed,
                self._count,
                *self.cfg.delay_range,
                wp.from_torch(self.processed_actions),
                wp.from_torch(self.delay_steps),
                wp.from_torch(self.action_history),
            ],
            device=self.device,
        )


def joint_actions(manager):
    actions = {}
    for name in manager.active_terms:
        outer = manager.get_term(name)
        delayed = type(outer) is WarpDelayedAction
        term = outer._term if delayed else outer
        if type(term) not in (
            JointPositionAction,
            JointVelocityAction,
            EncoderBiasJointPositionAction,
            TrackingJointPositionAction,
        ):
            return None

        def array(tensor, dtype, ndim):
            return (
                wp.from_torch(tensor, dtype=dtype)
                if tensor is not None
                else wp.empty((0,) * ndim, dtype=dtype, device=term.device)
            )

        def coefficients(value):
            return wp.from_torch(
                torch.as_tensor(value, dtype=term.raw_actions.dtype, device=term.device).expand_as(term.raw_actions)
            )

        motion = getattr(term, "_motion", None)
        ids = term._joint_ids
        if isinstance(ids, slice):
            ids = torch.arange(term._asset.num_joints, device=term.device, dtype=torch.int32)[ids]
        params = dict(
            raw=wp.from_torch(term.raw_actions),
            processed=wp.from_torch(term.processed_actions),
            ids=wp.from_torch(torch.as_tensor(ids, dtype=torch.int32, device=term.device)),
            scale=coefficients(term._scale),
            offset=coefficients(term._offset),
            clip=array(getattr(term, "_clip", None), wp.vec2, 2),
            bias=array(getattr(term, "_encoder_bias", None), wp.float32, 2),
            frames=array(motion.time_steps if motion else None, wp.int64, 1),
            reference=array(motion.motion.joint_pos if motion else None, wp.float32, 2),
            delay=array(outer.delay_steps if delayed else None, wp.int64, 1),
            history=array(outer.action_history if delayed else None, wp.float32, 3),
        )
        # MDP2 only exposes position and effort targets through its scene schema.
        if type(term) is JointVelocityAction:
            params["target"] = term._asset.actuators.target_command.velocity.warp
            outputs = {}
        else:
            outputs = {"target": mdp2.Entity(term.cfg.asset_name).joint_pos_target}
        actions[name] = mdp2.Action(
            mdp2.Term(warp=_joint_action, shape=("worlds", term.action_dim)),
            outputs=outputs,
            params=params,
        )
    return actions


@wp.func
def _reset_joint_action(
    world: int,
    raw: wp.array2d(dtype=float),
    previous: wp.array2d(dtype=float),
    processed: wp.array2d(dtype=float),
    delay: wp.array(dtype=wp.int64),
    history: wp.array3d(dtype=float),
    low: int,
    high: int,
    seed: int,
    count: wp.array(dtype=int),
    rng: wp.int32,
):
    for j in range(raw.shape[1]):
        raw[world, j] = 0.0
        previous[world, j] = 0.0
    if history.shape[0] > 0:
        if count.shape[0] > 0:
            state = _delay_rng(world, seed, count)
        else:
            state = wp.rand_init(rng)
        delay[world] = wp.int64(wp.randi(state, low, high + 1))
        for h in range(history.shape[1]):
            for j in range(history.shape[2]):
                history[world, h, j] = processed[world, j]


def joint_action_reset(term, action, previous, *, multiple):
    """Re-prime the physics-step delay line when MDP2 resets a world."""
    low, high = term.cfg.delay_range if isinstance(term, WarpDelayedAction) else (0, 0)
    buffers = {name: action.params[name] for name in ("raw", "processed", "delay", "history")}
    buffers["previous"] = wp.from_torch(previous)
    # Keep WarpDelayedAction's common per-world draw across mixed position and velocity commands.
    if multiple and isinstance(term, WarpDelayedAction):
        buffers.update(seed=term._reset_seed, count=term._count)
    else:
        buffers.update(seed=0, count=wp.empty(0, dtype=int, device=term.device))
    return mdp2.Event(mdp2.Term(warp=_reset_joint_action, random=True), params=dict(buffers, low=low, high=high))
