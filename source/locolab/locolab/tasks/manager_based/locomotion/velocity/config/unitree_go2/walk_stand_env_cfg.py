"""Upstream MDP2 walk/stand task with LocoLab's Go2 and a shared Z-RL policy."""

from isaaclab_tasks_experimental.mdp2.velocity.config.go2.flat_env_cfg import UnitreeGo2FlatWalkStandEnvCfg
from isaaclab_tasks_experimental.mdp2.velocity.velocity_env_cfg import FlatVelocitySceneCfg, contact_forces_on

from isaaclab.utils import configclass

from locolab.assets.robots.unitree.Go2.go2 import UNITREE_GO2_CFG

from .agents.z_rl_ppo_cfg import Go2RoughPPORunnerCfg
from .mdp_cfg import ROUGH_CONTACT_SENSOR_LINK_NAMES


@configclass
class Go2WalkStandEnvCfg(UnitreeGo2FlatWalkStandEnvCfg):
    group_decimation: dict[str, int] = {}
    scene: FlatVelocitySceneCfg = FlatVelocitySceneCfg(
        num_envs=4096,
        env_spacing=2.5,
        robot=UNITREE_GO2_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot"),
        contact_forces=contact_forces_on(ROUGH_CONTACT_SENSOR_LINK_NAMES),
    )


@configclass
class Go2WalkStandPPORunnerCfg(Go2RoughPPORunnerCfg):
    class_name = "locolab.utils.mdp2.z_rl.split_runner:SplitRunner"
    group_periods: dict[str, int] | None = None
    experiment_name = "go2_flat_walk_stand"
    max_iterations = 1000
    obs_groups = {"actor": ["policy"], "critic": ["policy"]}
    compute_command_metric_interval = 1

    def __post_init__(self):
        super().__post_init__()
        self.algorithm.symmetry_augmentation = False
        self.algorithm.symmetry_cfg = None
