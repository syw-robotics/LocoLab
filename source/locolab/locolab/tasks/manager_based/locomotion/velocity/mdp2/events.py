"""Randomize the encoder bias shared by velocity actions and observations."""

import warp as wp
from isaaclab_experimental import mdp2


@wp.func
def _encoder_bias(world: int, bias: wp.array2d(dtype=float), limits: wp.vec2, rng: wp.int32):
    for j in range(bias.shape[1]):
        bias[world, j] = wp.randf(wp.rand_init(rng, j), limits[0], limits[1])


def randomize_encoder_bias(env, robot, params):
    bias = wp.from_torch(env.scene[robot.name].encoder_bias)
    return mdp2.Event(mdp2.Term(warp=_encoder_bias, random=True), params={"bias": bias, "limits": params["bias_range"]})
