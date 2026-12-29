"""Short-window G1 motion tracking through NablaEngine gradients."""

from z_rl.adaptor.isaaclab import ZRlBaseRunnerCfg, ZRlMLPModelCfg, ZRlNablaPoAlgorithmCfg

from isaaclab.utils import configclass


@configclass
class G1TrackingNablaPORunnerCfg(ZRlBaseRunnerCfg):
    class_name = "z_rl.runners.differentiable_runner:DifferentiableRunner"
    differentiable_env = (
        "locolab.tasks.manager_based.locomotion.tracking.envs.differentiable_env:TrackingDifferentiableEnv.from_nabla"
    )
    experiment_name = "g1_flat_tracking_nabla_po"
    num_steps_per_env = 16
    max_iterations = 5000
    save_interval = 500
    obs_groups = {"actor": ["policy"]}
    actor = ZRlMLPModelCfg(
        hidden_dims=[512, 256, 128],
        activation="elu",
        obs_normalization=True,
        init_weights=(2**0.5, 2**0.5, 2**0.5, 0.01),
    )
    algorithm = ZRlNablaPoAlgorithmCfg(
        learning_rate=2e-4,
        gamma=0.99,
        step_rms=0.03,
        clip=3.0,
        action_noise=0.1,
        regression_steps=4,
    )
