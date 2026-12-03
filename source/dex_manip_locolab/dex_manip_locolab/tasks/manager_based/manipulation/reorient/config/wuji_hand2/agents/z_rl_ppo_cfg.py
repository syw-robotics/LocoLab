# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from z_rl.adaptor.isaaclab import ZRlMLPModelCfg, ZRlOnPolicyRunnerCfg, ZRlPpoAlgorithmCfg

from isaaclab.utils import configclass


@configclass
class BoundedGaussianDistributionCfg(ZRlMLPModelCfg.HeteroscedasticGaussianDistributionCfg):
    """State-dependent action noise with a floor, so that exploration does not collapse early."""

    std_range: tuple[float, float] = (0.2, 50.0)


@configclass
class WujiHand2CubePPORunnerCfg(ZRlOnPolicyRunnerCfg):
    # About 2 s of rollout at 50 Hz. The reference task collects 100 steps; 96 is a multiple of the 32
    # mini-batches, which Z-RL requires of envs * steps, so that the 10 environments of play still divide.
    num_steps_per_env = 96
    max_iterations = 5000
    save_interval = 500
    experiment_name = "wuji_hand2_cube_reorient"
    obs_groups = {"actor": ["policy"], "critic": ["critic"]}
    # The action term maps [-1, 1] to +-0.5 rad around the default joint position.
    clip_actions = 1.0
    # A diverged contact must stop the run instead of training on NaN.
    check_for_nan = True
    actor = ZRlMLPModelCfg(
        hidden_dims=[512, 256, 128],
        activation="elu",
        obs_normalization=True,
        distribution_cfg=BoundedGaussianDistributionCfg(init_std=0.5),
    )
    critic = ZRlMLPModelCfg(
        hidden_dims=[512, 512, 256, 128],
        activation="elu",
        obs_normalization=True,
    )
    algorithm = ZRlPpoAlgorithmCfg(
        num_learning_epochs=4,
        num_mini_batches=32,
        clip_param=0.2,
        gamma=0.996,
        lam=0.95,
        value_loss_coef=0.5,
        entropy_coef=0.001,
        learning_rate=1.0e-4,
        max_grad_norm=1.0,
        optimizer="adam",
        use_clipped_value_loss=False,
        schedule="fixed",
        desired_kl=0.01,
        # a single right hand has no mirror symmetry to exploit
        symmetry_augmentation=False,
    )
