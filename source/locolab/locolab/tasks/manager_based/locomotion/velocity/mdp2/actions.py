"""Reset delayed joint targets for the manager compatibility path."""

import torch
import warp as wp

from ..mdp.actions.delayed_actions import DelayedAction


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
