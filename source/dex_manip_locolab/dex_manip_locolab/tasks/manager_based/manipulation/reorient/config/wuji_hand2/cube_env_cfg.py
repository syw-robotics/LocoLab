# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass
from isaaclab.visualizers import VisualizerCfg

from dex_manip_locolab.utils.physics import ManipulationPhysicsCfg
from locolab.utils.scene import white_sky_light_cfg

##
# Pre-defined configs
##
from dex_manip_locolab.tasks.manager_based.manipulation.reorient.config.wuji_hand2.mdp_cfg import (  # isort: skip
    ActionsCfg,
    CommandsCfg,
    CurriculumsCfg,
    EventCfg,
    PolicyCfg,
    PrivilegedCfg,
    RewardsCfg,
    TerminationsCfg,
)
from dex_manip_locolab.assets.objects.cube.cube import REORIENT_CUBE_CFG  # isort: skip
from dex_manip_locolab.assets.robots.wuji.Hand2.hand2 import WUJI_HAND2_RIGHT_CFG  # isort: skip


##
# MDP definition
##
@configclass
class WujiHand2CubeObservationsCfg:
    """Configuration for Wuji Hand 2 cube reorientation observations"""

    policy: PolicyCfg = PolicyCfg()
    critic: PrivilegedCfg = PrivilegedCfg()

    policy.history_length = 3


##
# Scene definition
##
@configclass
class WujiHand2CubeSceneCfg(InteractiveSceneCfg):
    """Configuration for the Wuji Hand 2 holding a cube on its upturned palm"""

    # =====  robots  =====
    robot: ArticulationCfg = WUJI_HAND2_RIGHT_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

    # =====  objects  =====
    # Just above the palm, inside the cage grasp of the default joint position.
    object: RigidObjectCfg = REORIENT_CUBE_CFG.replace(
        prim_path="{ENV_REGEX_NS}/Cube", init_state=RigidObjectCfg.InitialStateCfg(pos=(-0.108, 0.0072, 0.5616))
    )

    # =====  lights  =====
    sky_light: AssetBaseCfg = white_sky_light_cfg()


##
# Environment configuration
##
@configclass
class WujiHand2CubeEnvCfg(ManagerBasedRLEnvCfg):
    """Configuration for the Wuji Hand 2 cube reorientation environment."""

    seed: int = 42

    # Scene settings
    scene: WujiHand2CubeSceneCfg = WujiHand2CubeSceneCfg(num_envs=8192, env_spacing=0.75)
    # Basic settings
    observations: WujiHand2CubeObservationsCfg = WujiHand2CubeObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    # MDP settings
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    curriculum: CurriculumsCfg = CurriculumsCfg()

    def __post_init__(self):
        """Post initialization."""
        # general settings
        self.decimation = 2
        self.episode_length_s = 50.0
        # simulation settings
        self.sim.dt = 0.01
        self.sim.render_interval = self.decimation
        self.sim.default_visualizer_cfg = VisualizerCfg(
            eye=(-0.1, -1.8, 1.4), lookat=(-0.1, -0.1, 0.5), focal_length=24.0
        )
        # physics settings
        self.sim.physics = ManipulationPhysicsCfg()


@configclass
class WujiHand2CubeEnvCfg_PLAY(WujiHand2CubeEnvCfg):
    def __post_init__(self) -> None:
        # post init of parent
        super().__post_init__()

        # make a smaller scene for play
        self.scene.num_envs = 10
        # one hand from its side, the goal frame above it
        self.sim.default_visualizer_cfg = VisualizerCfg(
            eye=(-0.09, -0.50, 0.76), lookat=(-0.09, 0.0, 0.57), focal_length=24.0
        )
        self.scene.env_spacing = 0.5
        self.commands.object_pose.debug_vis = True
        # draw the goal frame above the hand, where the object does not hide it
        self.commands.object_pose.marker_pos_offset = (0.0, 0.0, 0.1)
        # measure the nominal task: clean observations, a level hand, no pushes
        self.observations.policy.enable_corruption = False
        self.events.reset_hand_pitch = None
        self.events.push_object_by_setting_speed = None
        self.curriculum.push_speed_levels = None
