# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from isaaclab.utils import configclass

from z_rl.adaptor.isaaclab import (
    ZRlEncoderEstimationPpoAlgorithmCfg,
    ZRlMLPEncoderModelCfg,
    ZRlMLPModelCfg,
    ZRlMoEModelCfg,
    ZRlOnPolicyRunnerCfg,
    ZRlPpoAlgorithmCfg,
    ZRlRNNModelCfg,
    ZRlSymmetryCfg,
)


@configclass
class Go2RoughPPOBaseRunnerCfg(ZRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 10000
    save_interval = 500
    experiment_name = "go2_rough_velocity"
    obs_groups = {"actor": ["policy"], "critic": ["critic"]}
    algorithm = ZRlPpoAlgorithmCfg(
        num_learning_epochs=5,
        num_mini_batches=4,
        clip_param=0.2,
        gamma=0.99,
        lam=0.95,
        value_loss_coef=1.0,
        entropy_coef=0.01,
        learning_rate=1.0e-3,
        max_grad_norm=1.0,
        optimizer="muon_adamw",  # muon accelerates learning convergence
        use_cuda_graph=True,
        use_mixed_precision=True,
        use_fused_ppo_loss=True,
        use_clipped_value_loss=True,
        schedule="adaptive",
        desired_kl=0.01,
        symmetry_augmentation=True,
        symmetry_cfg=ZRlSymmetryCfg(
            use_mirror_loss=False,
            log_mirror_loss=True,
            mirror_loss_log_interval=100,
        ),
    )


@configclass
class Go2RoughPPORunnerCfg(Go2RoughPPOBaseRunnerCfg):
    actor = ZRlMLPModelCfg(
        hidden_dims=[512, 256, 128],
        activation="elu",
        obs_normalization=True,
        distribution_cfg=ZRlMLPModelCfg.GaussianDistributionCfg(init_std=1.0),
        init_weights=0.01,  # Use orthogonal init, which helps symmetry learning
    )
    critic = ZRlMLPModelCfg(
        hidden_dims=[512, 256, 128],
        activation="elu",
        obs_normalization=True,
        init_weights=0.01,  # Use orthogonal init, which helps symmetry learning
    )



@configclass
class Go2FlatPPORunnerCfg(Go2RoughPPORunnerCfg):
    def __post_init__(self):
        super().__post_init__()

        self.max_iterations = 2000
        self.experiment_name = "go2_flat_velocity"
